#include "robot/link/host_link.hpp"

#include "components/messaging/sample.hpp"
#include "devices/motors/motor_command.hpp"
#include "platform/stm32/usb_cdc.hpp"
#include "robot/data/control_input_hub.hpp"
#include "robot/data/telemetry_hub.hpp"

namespace robot::link {

namespace {
    // 当前机器人的电机配置校验。
    // 新增电机或改变某个槽位的型号、模式时，修改这里。
    bool matchesMotorCommand(protocol::MessageId id, const protocol::MotorCmdWire& command) noexcept {
        // 检查槽位范围、模式枚举、有限值、非负增益。
        if (!protocol::isSane(command)) {
            return false;
        }

        const auto slot = static_cast<motor::MotorSlot>(command.motor_slot);

        protocol::MessageId expected_id{};
        protocol::WireMotorMode expected_mode{};
        std::uint8_t expected_type{};

        switch (slot) {
        case motor::MotorSlot::left_front:
        case motor::MotorSlot::right_front:
        case motor::MotorSlot::right_back:
        case motor::MotorSlot::left_back:
            expected_id = protocol::MessageId::dji_motor_cmd;
            expected_mode = protocol::WireMotorMode::torque;
            expected_type = static_cast<std::uint8_t>(protocol::WireDjiMotorType::m3508);
        break;

        case motor::MotorSlot::joint1:
            expected_id = protocol::MessageId::dm_motor_cmd;
            expected_mode = protocol::WireMotorMode::mit;
            expected_type = static_cast<std::uint8_t>(protocol::WireDmMotorType::dm_j4310_2ec);
        break;

        case motor::MotorSlot::joint2:
            expected_id = protocol::MessageId::rs_motor_cmd;
            expected_mode = protocol::WireMotorMode::mit;
            expected_type = static_cast<std::uint8_t>(protocol::WireRsMotorType::rs01);
        break;
        case motor::MotorSlot::joint3:
            expected_id = protocol::MessageId::rs_motor_cmd;
            expected_mode = protocol::WireMotorMode::mit;
            expected_type = static_cast<std::uint8_t>(protocol::WireRsMotorType::rs05);
        break;

        default:
            return false;
        }

        return id == expected_id &&
            command.mode == static_cast<std::uint8_t>(expected_mode) &&
            (command.motor_type == protocol::any_motor_type || command.motor_type == expected_type);
    }

    } // namespace

    // 遥测周期：激光 50 Hz、电机 100 Hz、IMU 200 Hz、统计 2 Hz。
    const std::array<HostLink::TxEntry, HostLink::tx_entry_count_> HostLink::tx_table_{{
        {20U,  &HostLink::emitLaserDistance},
        {10U,  &HostLink::emitMotorState},
        {5U,   &HostLink::emitImuState},
        {500U, &HostLink::emitLinkStats}
    }};

    HostLink::HostLink(platform::UsbCdc& usb,
                       data::ControlInputHub& inputs,
                       data::TelemetryHub& telemetry) noexcept
        : usb_(usb)
        , inputs_(inputs)
        , telemetry_(telemetry) {
    }

    // ================================ RX ================================

    void HostLink::processRx(std::uint32_t now_ms) noexcept {
        for (std::size_t i = 0U; i < rx_budget_bytes_; ++i) {
            std::uint8_t byte = 0U;

            if (!usb_.popRxByte(byte)) {
                return;
            }

            protocol::FrameView frame{};
            const auto status = decoder_.pushByte(byte, frame);

            if (status == protocol::StreamDecodeStatus::frame_ready) {
                // frame 中的数据属于解码器，立即消费。
                dispatchFrame(frame, now_ms);
            } 
            else {
                accountDecodeStatus(status);
            }
        }
    }

    void HostLink::accountDecodeStatus(protocol::StreamDecodeStatus status) noexcept {
        switch (status) {
        case protocol::StreamDecodeStatus::crc_mismatch:
            bump(counters_.crc_error);
            break;

        case protocol::StreamDecodeStatus::cobs_error:
        case protocol::StreamDecodeStatus::invalid_frame:
            bump(counters_.cobs_error);
            break;

        case protocol::StreamDecodeStatus::frame_too_long:
            bump(counters_.frame_too_long);
            break;

        case protocol::StreamDecodeStatus::no_frame:
        case protocol::StreamDecodeStatus::empty_delimiter:
        case protocol::StreamDecodeStatus::frame_ready:
            break;
        }
    }

    void HostLink::dispatchFrame(const protocol::FrameView& frame, std::uint32_t now_ms) noexcept {
        const auto id = static_cast<protocol::MessageId>(frame.message_id);

        switch (id) {
        case protocol::MessageId::chassis_vel_cmd:
            handleChassisVelCmd(frame.payload,frame.payload_size, now_ms);
            return;

        case protocol::MessageId::dji_motor_cmd:
        case protocol::MessageId::dm_motor_cmd:
        case protocol::MessageId::rs_motor_cmd:
            handleMotorCmd(id,frame.payload,frame.payload_size, now_ms);
            return;

        default:
            // 未知消息，以及错误方向的上行遥测消息，都不接受。
            bump(counters_.unknown_id);
            return;
        }
    }

    void HostLink::handleChassisVelCmd(
        const std::uint8_t* payload,
        std::size_t payload_size,
        std::uint32_t now_ms) noexcept {

        protocol::ChassisVelCmdWire wire{};

        if (!protocol::parse(payload, payload_size, wire)) {
            bump(counters_.bad_length);
            return;
        }

        if (!protocol::isSane(wire)) {
            bump(counters_.bad_field);
            return;
        }

        (void)inputs_.publishChassis(
            chassis::ChassisVelCmd{
                .vx_m_s = wire.vx_m_s,
                .vy_m_s = wire.vy_m_s,
                .omega_rad_s = wire.omega_rad_s
            },
            now_ms);
    }

    void HostLink::handleMotorCmd(
        protocol::MessageId id,
        const std::uint8_t* payload,
        std::size_t payload_size,
        std::uint32_t now_ms) noexcept {

        protocol::MotorCmdWire wire{};

        if (!protocol::parse(payload, payload_size, wire)) {
            bump(counters_.bad_length);
            return;
        }

        if (!matchesMotorCommand(id, wire)) {
            bump(counters_.bad_field);
            return;
        }

        // matchesMotorCommand() 已完成范围和对应关系检查。
        const auto slot =
            static_cast<motor::MotorSlot>(wire.motor_slot);

        // 当前只接受 DJI Torque、DM/RS MIT。
        // 显式转换，避免依赖两套枚举的数值一致。
        const auto mode =
            wire.mode == static_cast<std::uint8_t>(
                            protocol::WireMotorMode::torque)
                ? device::MotorCommandMode::Torque
                : device::MotorCommandMode::Mit;

        // 只发布输入，控制权仲裁和电机输出由 ControlTask 完成。
        (void)inputs_.publishMotor(
            slot,
            device::MotorCommand{
                .mode = mode,
                .pos_rad = wire.pos_rad,
                .vel_rad_s = wire.vel_rad_s,
                .torque_nm = wire.torque_nm,
                .kp = wire.kp,
                .kd = wire.kd
            },
            now_ms);
    }

    // ================================ TX ================================

    void HostLink::processTx(std::uint32_t now_ms) noexcept {
        if (!usb_.hostReady()) {
            if (tx_schedule_initialized_) {
                // 沿用当前工程按连接阶段清理统计的行为。
                counters_ = {};
            }

            tx_schedule_initialized_ = false;
            return;
        }

        // 刚连接时只建立周期起点。
        if (!tx_schedule_initialized_) {
            last_tx_ms_.fill(now_ms);
            tx_schedule_initialized_ = true;
            return;
        }

        for (std::size_t i = 0U; i < tx_table_.size(); ++i) {
            const auto& entry = tx_table_[i];

            const auto elapsed_ms =
                static_cast<std::uint32_t>(
                    now_ms - last_tx_ms_[i]);

            if (elapsed_ms < entry.period_ms) {
                continue;
            }

            last_tx_ms_[i] = now_ms;

            // 在当前 HostLink 对象上调用表中登记的遥测函数。
            (this->*entry.emit)();
        }
    }

    bool HostLink::sendFrame(
        protocol::MessageId id,
        const std::uint8_t* payload,
        std::size_t payload_size) noexcept {

        // 编码过程中 USB 状态可能变化，再检查一次。
        if (!usb_.hostReady()) {
            bump(counters_.tx_dropped);
            return false;
        }

        const auto status = encoder_.encodeFrame(
            static_cast<std::uint8_t>(id),
            payload,
            payload_size);

        if (status != protocol::StreamEncodeStatus::ok) {
            bump(counters_.tx_dropped);
            return false;
        }

        // appendTx() 只追加缓冲，不等待 USB 发送。
        if (!usb_.appendTx(encoder_.wire(), encoder_.wireSize())) {
            bump(counters_.tx_dropped);
            return false;
        }

        return true;
    }

    void HostLink::emitLaserDistance() noexcept {
        messaging::Sample<device::LaserDistance> sample{};

        if (!telemetry_.readLaser(sample)) {
            return;
        }

        const protocol::LaserDistanceWire wire{
            .distance_mm = sample.value.distance_mm
        };

        (void)sendWire(
            protocol::MessageId::laser_distance,
            wire);
    }

    void HostLink::emitMotorState() noexcept {
        // 当前 MotorSlot 从 0 开始连续编号。
        for (std::size_t i = 0U; i < motor::motor_count; ++i) {
            sendMotorState(
                static_cast<motor::MotorSlot>(i));
        }
    }

    void HostLink::sendMotorState(
        motor::MotorSlot slot) noexcept {

        messaging::Sample<device::MotorState> sample{};

        if (!telemetry_.readMotor(slot, sample)) {
            return;
        }

        const protocol::MotorStateWire wire{
            .motor_slot = static_cast<std::uint8_t>(slot),
            .pos_rad = sample.value.pos_rad,
            .vel_rad_s = sample.value.vel_rad_s,
            .torque_nm = sample.value.torque_nm,
            .temperature_c = sample.value.temperature_c,
            .fault_code = sample.value.fault_code
        };

        (void)sendWire(
            protocol::MessageId::motor_state,
            wire);
    }

    void HostLink::emitImuState() noexcept {
        messaging::Sample<device::ImuState> sample{};

        if (!telemetry_.readImu(sample)) {
            return;
        }

        const protocol::ImuStateWire wire{
            .accel_x_m_s2 = sample.value.accel_m_s2[0],
            .accel_y_m_s2 = sample.value.accel_m_s2[1],
            .accel_z_m_s2 = sample.value.accel_m_s2[2],
            .gyro_x_rad_s = sample.value.gyro_rad_s[0],
            .gyro_y_rad_s = sample.value.gyro_rad_s[1],
            .gyro_z_rad_s = sample.value.gyro_rad_s[2],
            .fault_code = sample.value.fault_code
        };

        (void)sendWire(
            protocol::MessageId::imu_state,
            wire);
    }

    void HostLink::emitLinkStats() noexcept {
        const protocol::LinkStatsWire wire{
            .crc_error = counters_.crc_error,
            .cobs_error = counters_.cobs_error,
            .frame_too_long = counters_.frame_too_long,
            .unknown_id = counters_.unknown_id,
            .bad_length = counters_.bad_length,
            .bad_field = counters_.bad_field,
            .route_miss = counters_.route_miss,
            .tx_dropped = counters_.tx_dropped
        };

        (void)sendWire(
            protocol::MessageId::link_stats,
            wire);
    }

} // namespace robot::link