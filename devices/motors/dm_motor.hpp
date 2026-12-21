#pragma once

// 独立设备驱动：达妙 DM 系列电机协议编解码，仅依赖 C++20 标准库。

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>

namespace device {

class DmMotor final {
public:
    enum class Type : uint8_t {
        DM_J4310_2EC,
        DM_J4340_2EC,
    };

    enum class ControlMode : uint8_t {
        MIT,
        Pos_Vel,
        Vel,
    };

    struct CanFrame {
        uint32_t id{0U};
        bool extended{false};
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

    struct Config {
        explicit Config(Type motor_type, uint16_t command_id_value = 0x01U) noexcept
            : control_mode(ControlMode::MIT)
            , command_id(command_id_value)
            , reduction_ratio(defaultReductionRatio(motor_type))
            , kp_max(500.0f)
            , kd_max(5.0f)
            , pos_max(12.5f)
            , vel_max(45.0f)
            , tor_max(defaultMaxTorque(motor_type)) {}

        Config& set_reversed(bool value = true) noexcept {
            reversed = value;
            return *this;
        }
        Config& set_multi_turn_angle(bool value = true) noexcept {
            multi_turn_angle_enabled = value;
            return *this;
        }
        Config& set_reduction_ratio(float value) noexcept {
            reduction_ratio = value;
            return *this;
        }
        Config& set_control_mode(ControlMode value) noexcept {
            control_mode = value;
            return *this;
        }
        Config& set_command_id(uint16_t value) noexcept {
            command_id = value;
            return *this;
        }

        ControlMode control_mode;
        uint16_t command_id;
        float reduction_ratio;
        float kp_max;
        float kd_max;
        float pos_max;
        float vel_max;
        float tor_max;
        bool reversed{false};
        bool multi_turn_angle_enabled{false};
    };

    DmMotor() = delete;
    explicit DmMotor(const Config& config) noexcept {
        configure(config);
    }

    DmMotor(const DmMotor&) = delete;
    DmMotor& operator=(const DmMotor&) = delete;

    void configure(const Config& config) noexcept {
        control_mode_ = config.control_mode;
        command_id_ = config.command_id;
        kp_max_ = config.kp_max;
        kd_max_ = config.kd_max;
        pos_max_ = config.pos_max;
        vel_max_ = config.vel_max;
        tor_max_ = config.tor_max;
        reversed_sign_ = config.reversed ? -1.0f : 1.0f;
        feedback_ = {};
    }

    bool parseFeedback(const uint8_t* data, uint8_t length, uint32_t timestamp_ms = 0U) noexcept {
        if (data == nullptr || length != 8U) {
            return false;
        }

        // 高 4 位：状态/错误码（0=失能, 1=使能, 0x8~0xE=硬件故障）
        status_code_ = static_cast<uint8_t>((data[0] >> 4U) & 0x0FU);

        const uint16_t raw_pos = static_cast<uint16_t>(
            (static_cast<uint16_t>(data[1]) << 8U) | data[2]);
        const uint16_t raw_vel = static_cast<uint16_t>(
            (static_cast<uint16_t>(data[3]) << 4U) | (data[4] >> 4U));
        const uint16_t raw_tor = static_cast<uint16_t>(
            (static_cast<uint16_t>(data[4] & 0x0FU) << 8U) | data[5]);

        angle_ = uintToFloat(raw_pos, -pos_max_, pos_max_, 16) * reversed_sign_;
        vel_ = uintToFloat(raw_vel, -vel_max_, vel_max_, 12) * reversed_sign_;
        tor_ = uintToFloat(raw_tor, -tor_max_, tor_max_, 12) * reversed_sign_;
        temp_mos_ = static_cast<float>(data[6]);
        temp_rotor_ = static_cast<float>(data[7]);

        feedback_.pos_rad = angle_;
        feedback_.vel_rad_s = vel_;
        feedback_.torque_nm = tor_;
        feedback_.temperature_c = temp_mos_;
        feedback_.fault_code = (status_code_ >= 0x08U) ? status_code_ : 0U;
        feedback_.timestamp_ms = timestamp_ms;
        ++feedback_.sequence;
        feedback_.valid = true;
        return true;
    }

    CanFrame makeControlFrame(float pos, float vel, float kp, float kd, float torque) const noexcept {
        switch (control_mode_) {
        case ControlMode::MIT:
            return makeMitControlFrame(pos, vel, kp, kd, torque);
        case ControlMode::Pos_Vel:
            return makePositionVelocityFrame(pos, vel);
        case ControlMode::Vel:
            return makeVelocityFrame(vel);
        }
        return makeDataFrame();
    }

    CanFrame makeMitControlFrame(float pos, float vel, float kp, float kd, float torque) const noexcept {
        pos = clampFinite(pos * reversed_sign_, -pos_max_, pos_max_);
        vel = clampFinite(vel * reversed_sign_, -vel_max_, vel_max_);
        kp = clampFinite(kp, 0.0f, kp_max_);
        kd = clampFinite(kd, 0.0f, kd_max_);
        torque = clampFinite(torque * reversed_sign_, -tor_max_, tor_max_);

        const uint16_t raw_pos = floatToUint(pos, -pos_max_, pos_max_, 16U);
        const uint16_t raw_vel = floatToUint(vel, -vel_max_, vel_max_, 12U);
        const uint16_t raw_kp = floatToUint(kp, 0.0f, kp_max_, 12U);
        const uint16_t raw_kd = floatToUint(kd, 0.0f, kd_max_, 12U);
        const uint16_t raw_tor = floatToUint(torque, -tor_max_, tor_max_, 12U);

        CanFrame frame = makeDataFrame();
        frame.data[0] = static_cast<uint8_t>(raw_pos >> 8U);
        frame.data[1] = static_cast<uint8_t>(raw_pos & 0xFFU);
        frame.data[2] = static_cast<uint8_t>(raw_vel >> 4U);
        frame.data[3] = static_cast<uint8_t>(((raw_vel & 0x0FU) << 4U) | ((raw_kp >> 8U) & 0x0FU));
        frame.data[4] = static_cast<uint8_t>(raw_kp & 0xFFU);
        frame.data[5] = static_cast<uint8_t>(raw_kd >> 4U);
        frame.data[6] = static_cast<uint8_t>(((raw_kd & 0x0FU) << 4U) | ((raw_tor >> 8U) & 0x0FU));
        frame.data[7] = static_cast<uint8_t>(raw_tor & 0xFFU);
        return frame;
    }

    CanFrame makePositionVelocityFrame(float pos, float vel) const noexcept {
        pos = clampFinite(pos * reversed_sign_, -pos_max_, pos_max_);
        vel = clampFinite(vel * reversed_sign_, -vel_max_, vel_max_);

        CanFrame frame = makeDataFrame();
        writeLittleEndianFloat(frame.data, 0U, pos);
        writeLittleEndianFloat(frame.data, 4U, vel);
        return frame;
    }

    CanFrame makeVelocityFrame(float vel) const noexcept {
        vel = clampFinite(vel * reversed_sign_, -vel_max_, vel_max_);

        CanFrame frame = makeDataFrame();
        writeLittleEndianFloat(frame.data, 0U, vel);
        return frame;
    }

    CanFrame makeEnableFrame() const noexcept { return makeSpecialCommandFrame(0xFCU); }
    CanFrame makeDisableFrame() const noexcept { return makeSpecialCommandFrame(0xFDU); }
    CanFrame makeSaveZeroPositionFrame() const noexcept { return makeSpecialCommandFrame(0xFEU); }
    CanFrame makeClearErrorFrame() const noexcept { return makeSpecialCommandFrame(0xFBU); }

    const Feedback& feedback() const noexcept { return feedback_; }
    float angle() const noexcept { return angle_; }
    float velocity() const noexcept { return vel_; }
    float torque() const noexcept { return tor_; }
    float temperatureMos() const noexcept { return temp_mos_; }
    float temperatureRotor() const noexcept { return temp_rotor_; }
    float maxTorque() const noexcept { return tor_max_; }
    uint8_t statusCode() const noexcept { return status_code_; }

private:
    CanFrame makeDataFrame() const noexcept {
        return CanFrame{
            .id = command_id_,
            .extended = false,
            .length = 8U,
            .data = {},
        };
    }

    CanFrame makeSpecialCommandFrame(uint8_t command) const noexcept {
        CanFrame frame = makeDataFrame();
        frame.data.fill(0xFFU);
        frame.data[7] = command;
        return frame;
    }

    static void writeLittleEndianFloat(std::array<uint8_t, 8>& data, uint8_t offset, float value) noexcept {
        static_assert(sizeof(float) == sizeof(uint32_t));
        const uint32_t raw = std::bit_cast<uint32_t>(value);
        data[offset] = static_cast<uint8_t>(raw & 0xFFU);
        data[offset + 1U] = static_cast<uint8_t>((raw >> 8U) & 0xFFU);
        data[offset + 2U] = static_cast<uint8_t>((raw >> 16U) & 0xFFU);
        data[offset + 3U] = static_cast<uint8_t>((raw >> 24U) & 0xFFU);
    }

    static float clampFinite(float value, float minimum, float maximum) noexcept {
        if (!std::isfinite(value)) {
            return 0.0f;
        }
        return std::clamp(value, minimum, maximum);
    }

    static constexpr float defaultReductionRatio(Type type) noexcept {
        switch (type) {
        case Type::DM_J4310_2EC: return 10.0f;
        case Type::DM_J4340_2EC: return 40.0f;
        }
        return 1.0f;
    }

    static constexpr float defaultMaxTorque(Type type) noexcept {
        switch (type) {
        case Type::DM_J4310_2EC: return 12.5f;
        case Type::DM_J4340_2EC: return 27.0f;
        }
        return 0.0f;
    }

    static float uintToFloat(int x_int, float x_min, float x_max, int bits) noexcept {
        const float span = x_max - x_min;
        return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + x_min;
    }

    static uint16_t floatToUint(float value, float minimum, float maximum, uint8_t bits) noexcept {
        value = clampFinite(value, minimum, maximum);
        const float span = maximum - minimum;
        const uint32_t raw_max = (uint32_t{1U} << bits) - 1U;
        return static_cast<uint16_t>((value - minimum) * static_cast<float>(raw_max) / span);
    }

    uint8_t status_code_{0U};
    float angle_{0.0f};
    float vel_{0.0f};
    float tor_{0.0f};
    float temp_mos_{0.0f};
    float temp_rotor_{0.0f};
    float reversed_sign_{1.0f};

    ControlMode control_mode_{ControlMode::MIT};
    uint16_t command_id_{0x01U};
    float kp_max_{500.0f};
    float kd_max_{5.0f};
    float pos_max_{12.5f};
    float vel_max_{45.0f};
    float tor_max_{0.0f};

    Feedback feedback_{};
};

} // namespace device
