#pragma once

// 独立设备驱动：仅依赖 C++20 标准库，可直接复制到任意工程使用。

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

namespace device {

class DjiMotor final {
public:
    enum class Type : uint8_t {
        GM6020,
        GM6020_VOLTAGE,
        M3508,
        M2006,
    };

    enum class CommandGroup : uint16_t {
        M3508_M2006_1_4 = 0x200U,
        M3508_M2006_5_8 = 0x1FFU,
        GM6020_Current_1_4 = 0x1FEU,
        GM6020_Current_5_7 = 0x2FEU,
        GM6020_Voltage_1_4 = 0x1FFU,
        GM6020_Voltage_5_7 = 0x2FFU,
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
        explicit Config(Type type) noexcept
            : motor_type(type) {
            switch (type) {
            case Type::GM6020:
            case Type::GM6020_VOLTAGE:
                reduction_ratio = 1.0;
                break;
            case Type::M3508:
                reduction_ratio = 3591.0 / 187.0;
                break;
            case Type::M2006:
                reduction_ratio = 36.0;
                break;
            }
        }

        Config& set_encoder_zero_point(int value) noexcept {
            encoder_zero_point = value;
            return *this;
        }
        Config& set_reduction_ratio(double value) noexcept {
            reduction_ratio = value;
            return *this;
        }
        Config& set_reversed(bool value = true) noexcept {
            reversed = value;
            return *this;
        }
        Config& enable_multi_turn_angle(bool value = true) noexcept {
            multi_turn_angle_enabled = value;
            return *this;
        }

        Type motor_type;
        int encoder_zero_point{0};
        double reduction_ratio{1.0};
        bool reversed{false};
        bool multi_turn_angle_enabled{false};
    };

    explicit DjiMotor(const Config& config) noexcept {
        configure(config);
    }

    DjiMotor(const DjiMotor&) = delete;
    DjiMotor& operator=(const DjiMotor&) = delete;

    void configure(const Config& config) noexcept {
        encoder_zero_point_ = config.encoder_zero_point % raw_angle_max_;
        if (encoder_zero_point_ < 0) {
            encoder_zero_point_ += raw_angle_max_;
        }

        const double sign = config.reversed ? -1.0 : 1.0;
        raw_angle_to_angle_coeff_ =
            sign / config.reduction_ratio / raw_angle_max_ * 2.0 * std::numbers::pi;
        raw_velocity_to_velocity_coeff_ =
            sign / config.reduction_ratio / 60.0 * 2.0 * std::numbers::pi;

        double torque_constant = 0.0;
        double raw_current_max = 16384.0;
        double current_max = 20.0;
        switch (config.motor_type) {
        case Type::GM6020:
            torque_constant = 0.741;
            raw_current_max = 16384.0;
            current_max = 3.0;
            break;
        case Type::GM6020_VOLTAGE:
            torque_constant = 0.741;
            raw_current_max = 25000.0;
            current_max = 3.0;
            break;
        case Type::M3508:
            torque_constant = 0.3 * 187.0 / 3591.0;
            raw_current_max = 16384.0;
            current_max = 20.0;
            break;
        case Type::M2006:
            torque_constant = 0.18 / 36.0;
            raw_current_max = 16384.0;
            current_max = 10.0;
            break;
        }

        raw_current_to_torque_coeff_ =
            sign * config.reduction_ratio * torque_constant / raw_current_max * current_max;
        torque_to_raw_current_coeff_ = 1.0 / raw_current_to_torque_coeff_;
        max_torque_ = config.reduction_ratio * torque_constant * current_max;

        last_raw_angle_ = 0;
        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;
        angle_multi_turn_ = 0;
        angle_ = 0.0;
        velocity_ = 0.0;
        torque_ = 0.0;
        temperature_ = 0.0;
        feedback_ = {};
    }

    bool parseFeedback(const uint8_t* data, uint8_t length, uint32_t timestamp_ms = 0U) noexcept {
        if (data == nullptr || length != 8U) {
            return false;
        }

        const uint16_t raw_angle_u16 = readBigEndianU16(data[0], data[1]);
        if (raw_angle_u16 >= static_cast<uint16_t>(raw_angle_max_)) {
            return false;
        }

        const int raw_angle = static_cast<int>(raw_angle_u16);
        const int16_t raw_velocity = readBigEndianI16(data[2], data[3]);
        const int16_t raw_current = readBigEndianI16(data[4], data[5]);
        temperature_ = static_cast<double>(data[6]);

        int calibrated_raw = raw_angle - encoder_zero_point_;
        if (calibrated_raw < 0) {
            calibrated_raw += raw_angle_max_;
        }

        if (!multi_turn_angle_enabled_) {
            angle_ = raw_angle_to_angle_coeff_ * static_cast<double>(calibrated_raw);
            if (angle_ < 0.0) {
                angle_ += 2.0 * std::numbers::pi;
            }
        } else {
            auto diff = (static_cast<int64_t>(calibrated_raw) - angle_multi_turn_) % raw_angle_max_;
            if (diff <= -raw_angle_max_ / 2) {
                diff += raw_angle_max_;
            } else if (diff > raw_angle_max_ / 2) {
                diff -= raw_angle_max_;
            }
            angle_multi_turn_ += diff;
            angle_ = raw_angle_to_angle_coeff_ * static_cast<double>(angle_multi_turn_);
        }

        last_raw_angle_ = raw_angle;
        velocity_ = raw_velocity_to_velocity_coeff_ * static_cast<double>(raw_velocity);
        torque_ = raw_current_to_torque_coeff_ * static_cast<double>(raw_current);

        feedback_.pos_rad = static_cast<float>(angle_);
        feedback_.vel_rad_s = static_cast<float>(velocity_);
        feedback_.torque_nm = static_cast<float>(torque_);
        feedback_.temperature_c = static_cast<float>(temperature_);
        feedback_.fault_code = 0U;
        feedback_.timestamp_ms = timestamp_ms;
        ++feedback_.sequence;
        feedback_.valid = true;
        return true;
    }

    int16_t encodeTorque(double torque_nm) const noexcept {
        if (!std::isfinite(torque_nm)) {
            return 0;
        }
        torque_nm = std::clamp(torque_nm, -max_torque_, max_torque_);
        return static_cast<int16_t>(std::round(torque_to_raw_current_coeff_ * torque_nm));
    }

    static constexpr CanFrame packCommandFrame(CommandGroup group,
                                               const std::array<int16_t, 4>& raw_commands) noexcept {
        CanFrame frame{
            .id = static_cast<uint32_t>(group),
            .extended = false,
            .length = 8U,
            .data = {},
        };
        for (std::size_t i = 0U; i < 4U; ++i) {
            const auto raw = static_cast<uint16_t>(raw_commands[i]);
            frame.data[i * 2U] = static_cast<uint8_t>((raw >> 8U) & 0xFFU);
            frame.data[i * 2U + 1U] = static_cast<uint8_t>(raw & 0xFFU);
        }
        return frame;
    }

    int calibrateZeroPoint() noexcept {
        angle_multi_turn_ = 0;
        encoder_zero_point_ = last_raw_angle_;
        return encoder_zero_point_;
    }

    const Feedback& feedback() const noexcept { return feedback_; }
    double angle() const noexcept { return angle_; }
    double velocity() const noexcept { return velocity_; }
    double torque() const noexcept { return torque_; }
    double maxTorque() const noexcept { return max_torque_; }
    double temperature() const noexcept { return temperature_; }

private:
    static constexpr uint16_t readBigEndianU16(uint8_t high, uint8_t low) noexcept {
        return static_cast<uint16_t>((static_cast<uint16_t>(high) << 8U) | low);
    }

    static constexpr int16_t readBigEndianI16(uint8_t high, uint8_t low) noexcept {
        return std::bit_cast<int16_t>(readBigEndianU16(high, low));
    }

    static constexpr int raw_angle_max_ = 8192;
    int encoder_zero_point_{0};
    int last_raw_angle_{0};
    bool multi_turn_angle_enabled_{false};
    int64_t angle_multi_turn_{0};

    double raw_angle_to_angle_coeff_{0.0};
    double raw_velocity_to_velocity_coeff_{0.0};
    double raw_current_to_torque_coeff_{0.0};
    double torque_to_raw_current_coeff_{0.0};

    double angle_{0.0};
    double velocity_{0.0};
    double torque_{0.0};
    double max_torque_{0.0};
    double temperature_{0.0};
    Feedback feedback_{};
};

} // namespace device
