#pragma once

// 独立设备驱动：RobStride (RS01 / RS05) 电机协议编解码，仅依赖 C++20 标准库。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace device {

class RsMotor final {
public:
    enum class Type : uint8_t {
        RS01,
        RS05,
    };

    enum class CommunicationType : uint8_t {
        get_device_id = 0,
        mit_control = 1,
        feedback = 2,
        motor_enable = 3,
        motor_stop = 4,
        set_mechanical_zero = 6,
        set_parameter = 18,
        active_report = 24,
    };

    enum class OperatingState : uint8_t {
        reset = 0,
        calibration = 1,
        running = 2,
        unknown = 3,
    };

    enum class FaultFlag : uint8_t {
        under_voltage = 1U << 0U,
        phase_current = 1U << 1U,
        over_temperature = 1U << 2U,
        magnetic_encoder = 1U << 3U,
        overload = 1U << 4U,
        uncalibrated = 1U << 5U,
    };

    struct CanFrame {
        uint32_t id{0U};
        bool extended{true};
        uint8_t length{8U};
        std::array<uint8_t, 8> data{};
    };

    struct Feedback {
        float pos_rad{0.0f};
        float vel_rad_s{0.0f};
        float torque_nm{0.0f};
        float temperature_c{0.0f};
        uint32_t fault_code{0U};
        uint32_t timestamp_ms{0U};
        uint32_t sequence{0U};
        bool valid{false};
    };

    struct Limits {
        float position_min;
        float position_max;
        float velocity_min;
        float velocity_max;
        float torque_min;
        float torque_max;
        float kp_min;
        float kp_max;
        float kd_min;
        float kd_max;
    };

    struct Config {
        explicit constexpr Config(Type type_value, uint8_t motor_id_value) noexcept
            : type(type_value)
            , motor_id(motor_id_value) {}

        constexpr Config& set_host_id(uint8_t value) noexcept {
            host_id = value;
            return *this;
        }
        constexpr Config& set_reversed(bool value = true) noexcept {
            reversed = value;
            return *this;
        }
        constexpr Config& enable_multi_turn_angle(bool value = true) noexcept {
            multi_turn_angle_enabled = value;
            return *this;
        }

        Type type;
        uint8_t motor_id;
        uint8_t host_id{0xFDU};
        bool reversed{false};
        bool multi_turn_angle_enabled{false};
    };

    RsMotor() = delete;
    explicit RsMotor(const Config& config) noexcept {
        configure(config);
    }

    RsMotor(const RsMotor&) = delete;
    RsMotor& operator=(const RsMotor&) = delete;

    void configure(const Config& config) noexcept {
        type_ = config.type;
        limits_ = limitsFor(config.type);
        motor_id_ = config.motor_id;
        host_id_ = config.host_id;
        reversed_sign_ = config.reversed ? -1.0f : 1.0f;
        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;

        position_rad_ = 0.0f;
        velocity_rad_s_ = 0.0f;
        torque_nm_ = 0.0f;
        temperature_c_ = 0.0f;
        last_raw_position_rad_ = 0.0f;
        multi_turn_position_rad_ = 0.0f;
        feedback_fault_flags_ = 0U;
        operating_state_ = OperatingState::unknown;
        first_feedback_ = true;
        feedback_ = {};
    }

    uint32_t receiveRouteId() const noexcept {
        return static_cast<uint32_t>(motor_id_) << 8U;
    }

    static constexpr uint32_t receiveRouteMask() noexcept {
        return 0x0000FF00U;
    }

    bool parseFeedback(uint32_t ext_id,
                       const uint8_t* data,
                       uint8_t length,
                       uint32_t timestamp_ms = 0U) noexcept {
        if (data == nullptr || length != 8U) {
            return false;
        }

        const auto comm_type = static_cast<uint8_t>((ext_id >> 24U) & 0x1FU);
        if (comm_type != static_cast<uint8_t>(CommunicationType::feedback) &&
            comm_type != static_cast<uint8_t>(CommunicationType::active_report)) {
            return false;
        }

        const auto rx_motor_id = static_cast<uint8_t>((ext_id >> 8U) & 0xFFU);
        if (rx_motor_id != motor_id_) {
            return false;
        }

        feedback_fault_flags_ = static_cast<uint8_t>((ext_id >> 16U) & 0x3FU);
        operating_state_ = static_cast<OperatingState>((ext_id >> 22U) & 0x03U);

        const uint16_t raw_pos = readBigEndianU16(data[0], data[1]);
        const uint16_t raw_vel = readBigEndianU16(data[2], data[3]);
        const uint16_t raw_tor = readBigEndianU16(data[4], data[5]);
        const uint16_t raw_temp = readBigEndianU16(data[6], data[7]);

        const float raw_pos_rad = uint16ToFloat(raw_pos, limits_.position_min, limits_.position_max);

        if (first_feedback_) {
            last_raw_position_rad_ = raw_pos_rad;
            multi_turn_position_rad_ = raw_pos_rad;
            first_feedback_ = false;
        } else if (multi_turn_angle_enabled_) {
            multi_turn_position_rad_ += wrapPositionDelta(raw_pos_rad - last_raw_position_rad_);
        }

        position_rad_ = (multi_turn_angle_enabled_ ? multi_turn_position_rad_ : raw_pos_rad) * reversed_sign_;
        last_raw_position_rad_ = raw_pos_rad;

        velocity_rad_s_ = uint16ToFloat(raw_vel, limits_.velocity_min, limits_.velocity_max) * reversed_sign_;
        torque_nm_ = uint16ToFloat(raw_tor, limits_.torque_min, limits_.torque_max) * reversed_sign_;
        temperature_c_ = static_cast<float>(raw_temp) * 0.1f;

        feedback_.pos_rad = position_rad_;
        feedback_.vel_rad_s = velocity_rad_s_;
        feedback_.torque_nm = torque_nm_;
        feedback_.temperature_c = temperature_c_;
        feedback_.fault_code = static_cast<uint32_t>(feedback_fault_flags_);
        feedback_.timestamp_ms = timestamp_ms;
        ++feedback_.sequence;
        feedback_.valid = true;
        return true;
    }

    CanFrame makeEnableFrame() const noexcept {
        return makeCommandFrame(CommunicationType::motor_enable, static_cast<uint16_t>(host_id_));
    }

    CanFrame makeDisableFrame() const noexcept {
        return makeStopFrame();
    }

    CanFrame makeStopFrame(bool clear_fault = false) const noexcept {
        CanFrame frame = makeCommandFrame(CommunicationType::motor_stop, static_cast<uint16_t>(host_id_));
        frame.data[0] = clear_fault ? 1U : 0U;
        return frame;
    }

    CanFrame makeSetMechanicalZeroFrame() const noexcept {
        CanFrame frame = makeCommandFrame(CommunicationType::set_mechanical_zero, static_cast<uint16_t>(host_id_));
        frame.data[0] = 1U;
        return frame;
    }

    // 设置 run_mode (0x7005) = 0 (MIT 运控模式)
    CanFrame makeSetMitModeFrame() const noexcept {
        CanFrame frame = makeCommandFrame(CommunicationType::set_parameter, static_cast<uint16_t>(host_id_));
        frame.data = {0x05U, 0x70U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};
        return frame;
    }

    CanFrame makeActiveReportFrame(bool enabled) const noexcept {
        CanFrame frame = makeCommandFrame(CommunicationType::active_report, static_cast<uint16_t>(host_id_));
        frame.data = {1U, 2U, 3U, 4U, 5U, 6U, enabled ? uint8_t{1U} : uint8_t{0U}, 0U};
        return frame;
    }

    CanFrame makeMitControlFrame(float pos_rad,
                                 float vel_rad_s,
                                 float kp,
                                 float kd,
                                 float torque_nm) const noexcept {
        pos_rad = clampFinite(pos_rad * reversed_sign_, limits_.position_min, limits_.position_max);
        vel_rad_s = clampFinite(vel_rad_s * reversed_sign_, limits_.velocity_min, limits_.velocity_max);
        torque_nm = clampFinite(torque_nm * reversed_sign_, limits_.torque_min, limits_.torque_max);
        kp = clampFinite(kp, limits_.kp_min, limits_.kp_max);
        kd = clampFinite(kd, limits_.kd_min, limits_.kd_max);

        const uint16_t raw_torque = floatToUint16(torque_nm, limits_.torque_min, limits_.torque_max);
        CanFrame frame = makeCommandFrame(CommunicationType::mit_control, raw_torque);
        writeBigEndianU16(frame.data, 0U, floatToUint16(pos_rad, limits_.position_min, limits_.position_max));
        writeBigEndianU16(frame.data, 2U, floatToUint16(vel_rad_s, limits_.velocity_min, limits_.velocity_max));
        writeBigEndianU16(frame.data, 4U, floatToUint16(kp, limits_.kp_min, limits_.kp_max));
        writeBigEndianU16(frame.data, 6U, floatToUint16(kd, limits_.kd_min, limits_.kd_max));
        return frame;
    }

    const Feedback& feedback() const noexcept { return feedback_; }
    float position() const noexcept { return position_rad_; }
    float velocity() const noexcept { return velocity_rad_s_; }
    float torque() const noexcept { return torque_nm_; }
    float temperature() const noexcept { return temperature_c_; }
    float maxTorque() const noexcept { return limits_.torque_max; }
    uint8_t faultFlags() const noexcept { return feedback_fault_flags_; }
    bool hasAnyFault() const noexcept { return feedback_fault_flags_ != 0U; }
    OperatingState operatingState() const noexcept { return operating_state_; }
    uint8_t motorId() const noexcept { return motor_id_; }
    Type type() const noexcept { return type_; }

private:
    static constexpr Limits limitsFor(Type type) noexcept {
        switch (type) {
        case Type::RS01:
            return Limits{-12.57f, 12.57f, -44.0f, 44.0f, -17.0f, 17.0f, 0.0f, 500.0f, 0.0f, 5.0f};
        case Type::RS05:
            return Limits{-12.5663706f, 12.5663706f, -33.0f, 33.0f, -17.0f, 17.0f, 0.0f, 500.0f, 0.0f, 5.0f};
        }
        return limitsFor(Type::RS01);
    }

    static constexpr uint16_t readBigEndianU16(uint8_t high, uint8_t low) noexcept {
        return static_cast<uint16_t>((static_cast<uint16_t>(high) << 8U) | low);
    }

    static void writeBigEndianU16(std::array<uint8_t, 8>& data, uint8_t offset, uint16_t value) noexcept {
        data[offset] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
        data[offset + 1U] = static_cast<uint8_t>(value & 0xFFU);
    }

    static float uint16ToFloat(uint16_t value, float minimum, float maximum) noexcept {
        return minimum + static_cast<float>(value) * (maximum - minimum) / 65535.0f;
    }

    static float clampFinite(float value, float minimum, float maximum) noexcept {
        if (!std::isfinite(value)) {
            return 0.0f;
        }
        return std::clamp(value, minimum, maximum);
    }

    static uint16_t floatToUint16(float value, float minimum, float maximum) noexcept {
        value = clampFinite(value, minimum, maximum);
        const float scaled = (value - minimum) * 65535.0f / (maximum - minimum);
        return static_cast<uint16_t>(scaled + 0.5f);
    }

    float wrapPositionDelta(float delta) const noexcept {
        const float range = limits_.position_max - limits_.position_min;
        if (delta > range * 0.5f) {
            delta -= range;
        } else if (delta <= -range * 0.5f) {
            delta += range;
        }
        return delta;
    }

    static constexpr uint32_t makeExtendedId(CommunicationType type, uint16_t data, uint8_t target_id) noexcept {
        return (static_cast<uint32_t>(type) << 24U) |
               (static_cast<uint32_t>(data) << 8U) |
               static_cast<uint32_t>(target_id);
    }

    CanFrame makeCommandFrame(CommunicationType type, uint16_t data) const noexcept {
        return CanFrame{
            .id = makeExtendedId(type, data, motor_id_),
            .extended = true,
            .length = 8U,
            .data = {},
        };
    }

    Type type_{Type::RS01};
    Limits limits_{limitsFor(Type::RS01)};
    uint8_t motor_id_{0U};
    uint8_t host_id_{0xFDU};
    float reversed_sign_{1.0f};
    bool multi_turn_angle_enabled_{false};
    bool first_feedback_{true};

    float position_rad_{0.0f};
    float velocity_rad_s_{0.0f};
    float torque_nm_{0.0f};
    float temperature_c_{0.0f};
    float last_raw_position_rad_{0.0f};
    float multi_turn_position_rad_{0.0f};

    uint8_t feedback_fault_flags_{0U};
    OperatingState operating_state_{OperatingState::unknown};
    Feedback feedback_{};
};

} // namespace device
