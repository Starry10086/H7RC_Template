#include "app/app.hpp"
#include "app/rtos_entry.h"
#include "bsp/log.hpp"
#include "bsp/timebase.hpp"

#include "task.h"

#include <array>
#include <cstddef>

namespace app {

namespace {

constexpr ChassisConfig kChassisConfig{
    .type = ChassisType::Mecanum,
    .wheel_radius_m = 0.076f,
    .half_wheel_base_m = 0.2f,
    .half_wheel_track_m = 0.2f,
    .max_wheel_vel_rad_s = 40.0f,
};

constexpr WheelPidConfig kWheelPidConfig{
    .kp = 0.5,
    .ki = 0.0,
    .kd = 0.0,
    .max_torque_nm = 3.0,
    .integral_limit = 0.0,
};

// 将 0 耦合 Bmi088::IoOps 桥接到 Board::spi2 (FreeRTOS 互斥锁 + DMA 信号量)
bool bmi088SpiTransfer(void* ctx,
                       bool is_gyro,
                       const uint8_t* tx,
                       uint8_t* rx,
                       uint16_t len) noexcept {
    auto* b = static_cast<Board*>(ctx);
    const bsp::SpiChipSelect cs = is_gyro ? b->bmi088_gyro_cs : b->bmi088_accel_cs;
    return b->spi2.transfer(cs, tx, rx, len, 5U);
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

App g_app{};

} // namespace

App::App() noexcept
    : board_(board())
    , bmi088_(makeBmi088Io(board_),
              board_.bmi088_dma.tx.data(),
              board_.bmi088_dma.rx.data())
    , chassis_wheels_{
          MotorNode<device::DjiMotor>{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          MotorNode<device::DjiMotor>{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          MotorNode<device::DjiMotor>{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          MotorNode<device::DjiMotor>{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
      }
    , joint1_{device::DmMotor::Config{device::DmMotor::Type::DM_J4310_2EC, 0x01U}}
    , joint2_{device::RsMotor::Config{device::RsMotor::Type::RS01, 0x03U}}
    , joint3_{device::RsMotor::Config{device::RsMotor::Type::RS05, 0x01U}}
    , chassis_{kChassisConfig, kWheelPidConfig}
    , chassis_tx_{board_.can1,
                  device::DjiMotor::CommandGroup::M3508_M2006_1_4,
                  {&chassis_wheels_[0], &chassis_wheels_[1], &chassis_wheels_[2], &chassis_wheels_[3]}}
    , joint1_tx_{board_.can2, joint1_}
    , joint2_tx_{board_.can2, joint2_}
    , joint3_tx_{board_.can2, joint3_} {}

bool App::init() noexcept {
    if (initialized_) {
        return true;
    }

    if (!board_.init()) {
        return false;
    }

    // 绑定 CAN1 底盘四轮反馈回调 (0x201 ~ 0x204)
    for (std::size_t i = 0U; i < chassis_wheels_.size(); ++i) {
        if (!board_.can1.subscribe<&MotorNode<device::DjiMotor>::onCanFrame>(
                0x201U + static_cast<uint32_t>(i), chassis_wheels_[i])) {
            LOG_ERROR("CAN1 wheel[%lu] subscribe failed", static_cast<unsigned long>(i));
            return false;
        }
    }

    // 绑定 CAN2 机械臂关节反馈回调
    if (!board_.can2.subscribe<&MotorNode<device::DmMotor>::onCanFrame>(0x11U, joint1_) ||
        !board_.can2.subscribe<&MotorNode<device::RsMotor>::onCanFrame>(
            joint2_.driver().receiveRouteId(),
            joint2_,
            true,
            device::RsMotor::receiveRouteMask()) ||
        !board_.can2.subscribe<&MotorNode<device::RsMotor>::onCanFrame>(
            joint3_.driver().receiveRouteId(),
            joint3_,
            true,
            device::RsMotor::receiveRouteMask())) {
        LOG_ERROR("CAN2 arm motor subscribe failed");
        return false;
    }

    if (!board_.can1.start() || !board_.can2.start() || !board_.can3.start()) {
        LOG_ERROR("FDCAN start failed");
        return false;
    }

    // RS 电机要求先收到一帧零 MIT 命令，再按 Stop -> MIT 模式 -> Enable 顺序使能
    (void)joint1_tx_.sendZero();
    (void)joint2_tx_.sendZero();
    (void)joint3_tx_.sendZero();
    joint1_tx_.requestEnable();
    joint2_tx_.requestEnable();
    joint3_tx_.requestEnable();

    initialized_ = true;
    LOG_INFO("App initialized; FDCAN1..3 active, motor enable pending");
    return true;
}

void App::initSensors() noexcept {
    if (bmi088_.init()) {
        LOG_INFO("BMI088 ready (accel_id=0x%02x gyro_id=0x%02x)",
                 bmi088_.accelChipId(),
                 bmi088_.gyroChipId());
    } else {
        LOG_ERROR("BMI088 init failed (fault=%u accel_id=0x%02x gyro_id=0x%02x)",
                  static_cast<unsigned>(bmi088_.fault()),
                  bmi088_.accelChipId(),
                  bmi088_.gyroChipId());
    }
}

void App::controlTick(uint32_t now_ms) noexcept {
    // 1. 批量拉取并按内置回调表分发 CAN 接收帧
    board_.can1.pollRx();
    board_.can2.pollRx();
    board_.can3.pollRx();

    // 2. 原子读取最新控制指令快照
    ControlInputSnapshot inputs{};
    data_hub_.snapshotInputs(inputs);

    // 3. 执行底盘运动学/PID 与机械臂命令更新
    now_ms = bsp::nowMs();
    chassis_.process(now_ms, inputs, chassis_wheels_);
    applyArmCommands(inputs);

    // 4. 直接发送各电机 CAN 控制帧
    bool all_tx_ok = chassis_tx_.process(now_ms);
    all_tx_ok = joint1_tx_.process(now_ms) && all_tx_ok;
    all_tx_ok = joint2_tx_.process(now_ms) && all_tx_ok;
    all_tx_ok = joint3_tx_.process(now_ms) && all_tx_ok;
    if (!all_tx_ok) {
        motor_tx_failed_ticks_.fetch_add(1U, std::memory_order_relaxed);
    }

    // 5. 更新跨任务遥测快照
    publishMotorTelemetry();
}

void App::applyArmCommands(const ControlInputSnapshot& input) noexcept {
    const auto apply_mit = [&](MotorSlot slot, auto& node) {
        node.clearCommand();
        const std::size_t idx = toIndex(slot);
        if (!input.motors_valid[idx]) {
            return;
        }
        const auto& sample = input.motors[idx];
        if (sample.value.mode == MotorCommandMode::Mit) {
            node.setCommand(sample.value, sample.timestamp_ms);
        }
    };

    apply_mit(MotorSlot::joint1, joint1_);
    apply_mit(MotorSlot::joint2, joint2_);
    apply_mit(MotorSlot::joint3, joint3_);
}

void App::publishMotorTelemetry() noexcept {
    const auto publish = [&](MotorSlot slot, const auto& node) {
        bsp::Sample<MotorState> sample{};
        if (node.readStateSample(sample)) {
            (void)data_hub_.publishMotorState(slot, sample);
        }
    };

    for (std::size_t i = 0U; i < chassis_wheels_.size(); ++i) {
        publish(static_cast<MotorSlot>(i), chassis_wheels_[i]);
    }
    publish(MotorSlot::joint1, joint1_);
    publish(MotorSlot::joint2, joint2_);
    publish(MotorSlot::joint3, joint3_);
}

void App::sensorStep(uint32_t now_ms) noexcept {
    if (bmi088_.ready() && bmi088_.sample(now_ms)) {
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
    }

    drainLaserUart(now_ms);
}

void App::drainLaserUart(uint32_t now_ms) noexcept {
    if (board_.uart10.consumeDiscontinuity()) {
        mtl1_.resetParser();
    }

    std::array<uint8_t, 128U> buf{};
    std::size_t budget = 512U;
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

void App::linkStep(uint32_t /*now_ms*/) noexcept {
    // 预留给后续 micro-ROS 接入：
    // - 传输层直接对接 board_.usb_cdc.hostReady() / read(..., timeout_ms) / write(..., timeout_ms)
    // - 订阅回调通过 data_hub_.publishChassisCmd() / publishMotorCmd() 下发控制指令
    // - 发布定时器通过 data_hub_.readImuState() / readMotorState() / readLaserState() 读取遥测
    // 当前未接入上位机协议时阻塞等待并清空主机偶发输入，0% CPU 占用。
    std::array<uint8_t, 64U> discard{};
    (void)board_.usb_cdc.read(discard.data(), discard.size(), 100U);
}

void App::diagnosticsStep() noexcept {
    const uint32_t cpu_permille = AppRtos_CpuUsagePermille();
    const auto can1_stats = board_.can1.stats();
    const auto can2_stats = board_.can2.stats();

    LOG_INFO("RTOS cpu=%lu.%lu%% missed=%lu tx_fail=%lu stack_free(ctrl/sens/link)=%lu/%lu/%lu",
             static_cast<unsigned long>(cpu_permille / 10U),
             static_cast<unsigned long>(cpu_permille % 10U),
             static_cast<unsigned long>(AppRtos_ControlMissedTicks()),
             static_cast<unsigned long>(motor_tx_failed_ticks_.load(std::memory_order_relaxed)),
             static_cast<unsigned long>(AppRtos_ControlStackHighWaterMark()),
             static_cast<unsigned long>(AppRtos_SensorStackHighWaterMark()),
             static_cast<unsigned long>(AppRtos_LinkStackHighWaterMark()));

    LOG_INFO("CAN1 rx=%lu tx=%lu drop=%lu err=%lu | CAN2 rx=%lu tx=%lu drop=%lu err=%lu",
             static_cast<unsigned long>(can1_stats.received_frames),
             static_cast<unsigned long>(can1_stats.transmitted_frames),
             static_cast<unsigned long>(can1_stats.dropped_frames),
             static_cast<unsigned long>(can1_stats.hal_errors),
             static_cast<unsigned long>(can2_stats.received_frames),
             static_cast<unsigned long>(can2_stats.transmitted_frames),
             static_cast<unsigned long>(can2_stats.dropped_frames),
             static_cast<unsigned long>(can2_stats.hal_errors));
}

App& instance() noexcept {
    return g_app;
}

} // namespace app
