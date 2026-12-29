#include "app/app.hpp"
#include "app/rtos_entry.h"
#include "app/microros_port.hpp"
#include "bsp/log.hpp"
#include "bsp/timebase.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <array>
#include <cstddef>

namespace app {

namespace {

// 将 0 耦合 Bmi088::IoOps 桥接到 Board::spi2 (FreeRTOS 互斥锁 + DMA 信号量)
bool bmi088SpiTransfer(void* ctx,
                       bool is_gyro,
                       const uint8_t* tx,
                       uint8_t* rx,
                       uint16_t len) noexcept {
    auto* b = static_cast<Board*>(ctx);
    const bsp::SpiChipSelect cs = is_gyro ? b->bmi088_gyro_cs : b->bmi088_accel_cs;
    return b->spi2.transfer(cs, tx, rx, len, config::kBmi088SpiTimeoutMs);
}

void bmi088DelayMs(void*, uint32_t ms) noexcept {
    if (ms > 0U) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

device::Bmi088::IoOps makeBmi088Io(Board& b) noexcept {
    return device::Bmi088::IoOps{
        .ctx = &b,
        .transfer = &bmi088SpiTransfer,
        .delayMs = &bmi088DelayMs,
    };
}

constexpr device::Bmi088::Config kBmi088Config{
    .boot_wait_ms = 30U,
    .power_change_wait_ms = 5U,
    .max_consecutive_errors = config::kBmi088MaxConsecutiveErrors,
};

void onCliArmPowerRequest(void* ctx, ArmPowerAction action) noexcept {
    static_cast<App*>(ctx)->requestArmPower(action);
}

App g_app{};

} // namespace

App::App() noexcept
    : board_(board())
    , bmi088_(makeBmi088Io(board_),
              board_.bmi088_dma.tx.data(),
              board_.bmi088_dma.rx.data(),
              kBmi088Config)
    , chassis_wheels_{
          DjiMotor{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          DjiMotor{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          DjiMotor{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          DjiMotor{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
      }
    , joint1_{device::DjiMotor::Config{config::kJoint1Gm6020Type}}
    , joint2_{board_.can2, device::RsMotor::Config{device::RsMotor::Type::RS01, config::kJoint2Rs01Id}}
    , joint3_{board_.can2, device::DmMotor::Config{device::DmMotor::Type::DM_J4310_2EC, config::kJoint3DmCmdId}}
    , chassis_{config::kChassis, config::kWheelPid}
    , usb_cli_{board_.usb_cdc, data_hub_, &onCliArmPowerRequest, this}
    , microros_node_{board_.usb_cdc, data_hub_} {}

bool App::init() noexcept {
    if (initialized_) {
        return true;
    }

    if (!board_.init()) {
        return false;
    }

    // 绑定 CAN1 底盘四轮反馈回调
    for (std::size_t i = 0U; i < chassis_wheels_.size(); ++i) {
        if (!chassis_wheels_[i].bindCan(board_.can1, config::kChassisDjiBaseRxId + static_cast<uint32_t>(i))) {
            LOG_ERROR("CAN1 wheel[%lu] subscribe failed", static_cast<unsigned long>(i));
            return false;
        }
    }

    // 绑定 CAN2 机械臂关节反馈回调
    if (!joint1_.bindCan(board_.can2, config::kJoint1Gm6020RxId) ||
        !joint2_.bindCan() ||
        !joint3_.bindCan(config::kJoint3DmRxId)) {
        LOG_ERROR("CAN2 arm motor subscribe failed");
        return false;
    }

    if (!board_.can1.start() || !board_.can2.start() || !board_.can3.start()) {
        LOG_ERROR("FDCAN start failed");
        return false;
    }

    // MIT 电机发零帧并请求按协议顺序使能（GM6020 无需单独使能帧）
    joint2_.arm();
    joint3_.arm();

    initialized_ = true;
    LOG_INFO("App initialized; FDCAN1..3 active, motor enable pending");
    return true;
}

void App::initSensors() noexcept {
    last_bmi_retry_ms_ = bsp::nowMs();
    if (bmi088_.init()) {
        LOG_INFO("BMI088 ready (accel_id=0x%02x gyro_id=0x%02x)",
                 bmi088_.accelChipId(),
                 bmi088_.gyroChipId());
    } else {
        LOG_ERROR("BMI088 init failed (fault=%u accel_id=0x%02x gyro_id=0x%02x); will auto-retry",
                  static_cast<unsigned>(bmi088_.fault()),
                  bmi088_.accelChipId(),
                  bmi088_.gyroChipId());
    }
}

void App::requestArmPower(ArmPowerAction action) noexcept {
    arm_power_request_.store(static_cast<uint8_t>(action), std::memory_order_release);
}

void App::handleArmPowerRequest() noexcept {
    const auto action = static_cast<ArmPowerAction>(
        arm_power_request_.exchange(static_cast<uint8_t>(ArmPowerAction::None), std::memory_order_acq_rel));
    if (action == ArmPowerAction::Arm) {
        joint2_.arm();
        joint3_.arm();
    } else if (action == ArmPowerAction::Disarm) {
        joint2_.requestDisable();
        joint3_.requestDisable();
    }
}

void App::controlTick() noexcept {
    // 0. 在 ControlTask 上下文中安全处理上层使能/失能请求
    handleArmPowerRequest();

    // 1. 批量拉取并按内置回调表分发 CAN 接收帧
    board_.can1.pollRx();
    board_.can2.pollRx();
    board_.can3.pollRx();

    // 2. 原子读取最新控制指令快照
    ControlInputSnapshot inputs{};
    data_hub_.snapshotInputs(inputs);

    // 3. 执行底盘运动学/PID 与机械臂命令更新
    const uint32_t now_ms = bsp::nowMs();
    chassis_.process(now_ms, inputs, chassis_wheels_);
    applyArmCommands(inputs);

    // 4. 发送各电机 CAN 控制帧
    bool all_tx_ok = sendDjiGroup(board_.can1, config::kChassisDjiTxGroup, chassis_wheels_, now_ms);
    std::array<const DjiMotor*, 4U> joint1_group{};
    joint1_group[config::kJoint1Gm6020Slot] = &joint1_;
    all_tx_ok = sendDjiGroup(board_.can2, config::kJoint1Gm6020TxGroup, joint1_group, now_ms) && all_tx_ok;
    all_tx_ok = joint2_.transmit(now_ms) && all_tx_ok;
    all_tx_ok = joint3_.transmit(now_ms) && all_tx_ok;
    if (!all_tx_ok) {
        motor_tx_failed_ticks_.fetch_add(1U, std::memory_order_relaxed);
    }

    // 5. 单次临界区整包发布 7 颗电机遥测快照
    publishMotorTelemetry();
}

void App::applyArmCommands(const ControlInputSnapshot& input) noexcept {
    const auto apply_cmd = [&](MotorSlot slot, MotorCommandMode expected_mode, auto& motor) {
        motor.clearCommand();
        const std::size_t idx = toIndex(slot);
        if (!input.motors_valid[idx]) {
            return;
        }
        const auto& sample = input.motors[idx];
        if (sample.value.mode == expected_mode) {
            motor.setCommand(sample.value, sample.timestamp_ms);
        }
    };

    apply_cmd(MotorSlot::joint1, MotorCommandMode::Torque, joint1_);
    apply_cmd(MotorSlot::joint2, MotorCommandMode::Mit, joint2_);
    apply_cmd(MotorSlot::joint3, MotorCommandMode::Mit, joint3_);
}

void App::publishMotorTelemetry() noexcept {
    MotorTelemetrySnapshot snap{};
    const auto fill = [&](MotorSlot slot, const auto& motor) {
        const std::size_t idx = toIndex(slot);
        snap.valid[idx] = motor.readStateSample(snap.motors[idx]);
    };

    for (std::size_t i = 0U; i < chassis_wheels_.size(); ++i) {
        fill(static_cast<MotorSlot>(i), chassis_wheels_[i]);
    }
    fill(MotorSlot::joint1, joint1_);
    fill(MotorSlot::joint2, joint2_);
    fill(MotorSlot::joint3, joint3_);

    data_hub_.publishMotorTelemetry(snap);
}

void App::sensorStep(uint32_t now_ms) noexcept {
    // BMI088 失联或上电初始化失败时，每隔 kBmi088RetryPeriodMs 自动重连自愈
    if (!bmi088_.ready()) {
        if ((now_ms - last_bmi_retry_ms_) >= config::kBmi088RetryPeriodMs) {
            last_bmi_retry_ms_ = now_ms;
            if (bmi088_.init()) {
                LOG_INFO("BMI088 recovered (accel_id=0x%02x gyro_id=0x%02x)",
                         bmi088_.accelChipId(),
                         bmi088_.gyroChipId());
            }
        }
    } else if (bmi088_.sample(now_ms)) {
        const auto& d = bmi088_.data();
        ImuState state{};
        state.accel_m_s2[0] = d.accel_m_s2[0];
        state.accel_m_s2[1] = d.accel_m_s2[1];
        state.accel_m_s2[2] = d.accel_m_s2[2];
        state.gyro_rad_s[0] = d.gyro_rad_s[0];
        state.gyro_rad_s[1] = d.gyro_rad_s[1];
        state.gyro_rad_s[2] = d.gyro_rad_s[2];
        data_hub_.publishImuState(bsp::Sample<ImuState>{
            .value = state,
            .timestamp_ms = d.timestamp_ms,
            .sequence = d.sequence,
        });
    } else if (!bmi088_.ready()) {
        last_bmi_retry_ms_ = now_ms;
        LOG_WARN("BMI088 offline after %u consecutive SPI errors (total=%lu); auto-retry scheduled",
                 static_cast<unsigned>(bmi088_.consecutiveErrors()),
                 static_cast<unsigned long>(bmi088_.totalErrors()));
    }

    drainLaserUart(now_ms);
}

void App::drainLaserUart(uint32_t now_ms) noexcept {
    if (board_.uart10.consumeDiscontinuity()) {
        mtl1_.resetParser();
    }

    std::array<uint8_t, 128U> buf{};
    std::size_t budget = config::kLaserRxBudgetBytes;
    const uint32_t prev_seq = mtl1_.data().sequence;

    while (budget > 0U) {
        const std::size_t chunk = (budget < buf.size()) ? budget : buf.size();
        const std::size_t n = board_.uart10.read(buf.data(), chunk, 0U);
        if (n == 0U) {
            break;
        }
        mtl1_.feed(buf.data(), n, now_ms);
        budget -= n;
    }

    const auto& d = mtl1_.data();
    if (d.valid && d.sequence != prev_seq) {
        data_hub_.publishLaserState(bsp::Sample<LaserState>{
            .value = LaserState{.distance_mm = d.distance_mm},
            .timestamp_ms = d.timestamp_ms,
            .sequence = d.sequence,
        });
    }
}

void App::linkStep() noexcept {
    #if defined(APP_ENABLE_MICROROS)
        microros_node_.step();
    #else
        usb_cli_.step();
    #endif
}

void App::diagnosticsStep() noexcept {
    const uint32_t now_ms = bsp::nowMs();
    const uint32_t cpu_permille = AppRtos_CpuUsagePermille();
    const auto can1_stats = board_.can1.stats();
    const auto can2_stats = board_.can2.stats();

    // 全部通过线程安全的 DataHub 快照统计在线状态（零跨任务竞态）
    uint8_t motors_online_mask = 0U;
    MotorTelemetrySnapshot motors_snap{};
    if (data_hub_.snapshotMotors(motors_snap)) {
        for (std::size_t i = 0U; i < kMotorCount; ++i) {
            if (motors_snap.valid[i] &&
                bsp::sampleFresh(now_ms, motors_snap.motors[i].timestamp_ms, config::kMotorFeedbackTimeoutMs)) {
                motors_online_mask |= static_cast<uint8_t>(1U << i);
            }
        }
    }

    bsp::Sample<ImuState> imu_snap{};
    const bool imu_online = data_hub_.readImuState(imu_snap) &&
                            bsp::sampleFresh(now_ms, imu_snap.timestamp_ms, config::kBmi088OfflineTimeoutMs);

    bsp::Sample<LaserState> laser_snap{};
    const bool laser_online = data_hub_.readLaserState(laser_snap) &&
                              bsp::sampleFresh(now_ms, laser_snap.timestamp_ms, config::kLaserOfflineTimeoutMs);

    LOG_INFO("RTOS cpu=%lu.%lu%% missed=%lu tx_fail=%lu stack(c/s/l)=%lu/%lu/%lu",
             static_cast<unsigned long>(cpu_permille / 10U),
             static_cast<unsigned long>(cpu_permille % 10U),
             static_cast<unsigned long>(AppRtos_ControlMissedTicks()),
             static_cast<unsigned long>(motor_tx_failed_ticks_.load(std::memory_order_relaxed)),
             static_cast<unsigned long>(AppRtos_ControlStackHighWaterMark()),
             static_cast<unsigned long>(AppRtos_SensorStackHighWaterMark()),
             static_cast<unsigned long>(AppRtos_LinkStackHighWaterMark()));

    LOG_INFO("DEV motors=0x%02X imu=%u laser=%u(%lumm) | CAN1 rx=%lu tx=%lu err=%lu | CAN2 rx=%lu tx=%lu err=%lu",
             static_cast<unsigned>(motors_online_mask),
             imu_online ? 1U : 0U,
             laser_online ? 1U : 0U,
             static_cast<unsigned long>(laser_online ? laser_snap.value.distance_mm : 0U),
             static_cast<unsigned long>(can1_stats.received_frames),
             static_cast<unsigned long>(can1_stats.transmitted_frames),
             static_cast<unsigned long>(can1_stats.hal_errors + can1_stats.dropped_frames),
             static_cast<unsigned long>(can2_stats.received_frames),
             static_cast<unsigned long>(can2_stats.transmitted_frames),
             static_cast<unsigned long>(can2_stats.hal_errors + can2_stats.dropped_frames));

    #if defined(APP_ENABLE_MICROROS)
        const auto uros_mem = microros_port::allocatorStats();
        LOG_INFO("UROS conn=%u heap(cur/peak/fail)=%lu/%lu/%lu free=%lu",
                microros_node_.connected() ? 1U : 0U,
                static_cast<unsigned long>(uros_mem.current_bytes),
                static_cast<unsigned long>(uros_mem.peak_bytes),
                static_cast<unsigned long>(uros_mem.failed_count),
                static_cast<unsigned long>(xPortGetFreeHeapSize()));
    #endif
}

App& instance() noexcept {
    return g_app;
}

} // namespace app
