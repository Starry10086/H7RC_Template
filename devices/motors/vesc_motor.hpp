#pragma once

// 独立设备驱动：VESC 电调 CAN 协议编解码，仅依赖 C++20 标准库（无 OS 时钟依赖）。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace device {

class VescMotor final {
public:
    enum class StatusPacketId : uint8_t {
        Status1 = 9U,   // ERPM, 总电流, 占空比
        Status2 = 14U,
        Status3 = 15U,
        Status4 = 16U,  // FET温度, 电机温度, 输入电流, PID位置
        Status5 = 27U,
        Status6 = 58U,
    };

    enum class CommandPacketId : uint8_t {
        SetDuty = 0U,
        SetCurrent = 1U,
        SetCurrentBrake = 2U,
        SetRpm = 3U,
        SetPos = 4U,
    };

    struct CanFrame {
        uint32_t id{0U};
        bool extended{true};
        uint8_t length{4U};
        std::array<uint8_t, 8> data{};
    };

    struct Feedback {
        float pos_rad{0.0f};
        float vel_rad_s{0.0f};
        float torque_nm{0.0f};
        float current_a{0.0f};
        float temperature_c{0.0f};
        uint32_t fault_code{0U};
        uint32_t timestamp_ms{0U};
        uint32_t sequence{0U};
        bool valid{false};
    };

    struct Config {
        explicit Config(uint8_t motor_id_value = 1U) noexcept
            : motor_id(motor_id_value) {}

        Config& set_motor_id(uint8_t id) noexcept { motor_id = id; return *this; }
        Config& set_pole_pairs(int value) noexcept { pole_pairs = value; return *this; }
        Config& set_kt_rough(float value) noexcept { kt_rough = value; return *this; }
        Config& set_max_vel(float value) noexcept { max_vel = value; return *this; }
        Config& set_max_tor(float value) noexcept { max_tor = value; return *this; }
        Config& set_reversed(bool value = true) noexcept { reversed = value; return *this; }
        Config& set_encoder_zero_point(float deg) noexcept { encoder_zero_point = deg; return *this; }
        Config& enable_auto_zero(bool value = true) noexcept { auto_set_zero_point = value; return *this; }
        Config& enable_multi_turn_angle(bool value = true) noexcept { multi_turn_angle_enabled = value; return *this; }

        uint8_t motor_id{1U};
        int pole_pairs{21};
        float kt_rough{0.064f};
        float max_vel{60.0f};
        float max_tor{1.5f};
        float max_current{43.0f};
        float encoder_zero_point{0.0f};
        bool reversed{false};
        bool auto_set_zero_point{false};
        bool multi_turn_angle_enabled{false};
    };

    VescMotor() noexcept {
        configure(Config{});
    }

    explicit VescMotor(const Config& config) noexcept {
        configure(config);
    }

    VescMotor(const VescMotor&) = delete;
    VescMotor& operator=(const VescMotor&) = delete;

    void configure(const Config& config) noexcept {
        motor_id_ = config.motor_id;
        pole_pairs_ = (config.pole_pairs > 0) ? config.pole_pairs : 1;
        kt_rough_ = (config.kt_rough > 0.0f) ? config.kt_rough : 0.064f;
        max_vel_ = config.max_vel;
        max_tor_ = config.max_tor;
        max_current_ = config.max_current;
        encoder_zero_point_ = config.encoder_zero_point;
        sign_reversed_ = config.reversed ? -1.0f : 1.0f;
        auto_set_zero_point_ = config.auto_set_zero_point;
        multi_turn_enabled_ = config.multi_turn_angle_enabled;

        first_pos_update_ = true;
        total_turns_ = 0;
        last_raw_pos_deg_ = 0.0f;
        feedback_ = {};
    }

    bool parseFeedback(uint32_t ext_id,
                       const uint8_t* data,
                       uint8_t length,
                       uint32_t timestamp_ms = 0U) noexcept {
        if (data == nullptr || length < 8U || (ext_id & 0xFFU) != motor_id_) {
            return false;
        }

        const auto packet = static_cast<StatusPacketId>((ext_id >> 8U) & 0xFFU);
        if (packet == StatusPacketId::Status1) {
            const int32_t erpm = readBigEndianI32(data);
            const int16_t raw_current = readBigEndianI16(data[4], data[5]);
            const float rpm = sign_reversed_ * static_cast<float>(erpm) / static_cast<float>(pole_pairs_);
            const float vel = rpm * 2.0f * std::numbers::pi_v<float> / 60.0f;

            feedback_.vel_rad_s = std::clamp(vel, -max_vel_, max_vel_);
            feedback_.current_a = static_cast<float>(raw_current) * 0.1f;
            feedback_.torque_nm = sign_reversed_ * feedback_.current_a * kt_rough_;
        } else if (packet == StatusPacketId::Status4) {
            const int16_t raw_motor_temp = readBigEndianI16(data[2], data[3]);
            const int16_t raw_pid_pos = readBigEndianI16(data[6], data[7]);
            const float pid_pos_deg = static_cast<float>(raw_pid_pos) / 50.0f;

            if (first_pos_update_ && auto_set_zero_point_) {
                encoder_zero_point_ = pid_pos_deg;
            }

            float raw_pos_deg = pid_pos_deg - encoder_zero_point_;
            if (raw_pos_deg < 0.0f) {
                raw_pos_deg += 360.0f;
            }

            if (first_pos_update_) {
                last_raw_pos_deg_ = raw_pos_deg;
                first_pos_update_ = false;
            } else {
                const float diff = raw_pos_deg - last_raw_pos_deg_;
                if (diff > 180.0f) {
                    --total_turns_;
                } else if (diff < -180.0f) {
                    ++total_turns_;
                }
                last_raw_pos_deg_ = raw_pos_deg;
            }

            const float final_deg = multi_turn_enabled_
                ? (static_cast<float>(total_turns_) * 360.0f + raw_pos_deg)
                : raw_pos_deg;

            feedback_.pos_rad = sign_reversed_ * final_deg * (std::numbers::pi_v<float> / 180.0f);
            feedback_.temperature_c = static_cast<float>(raw_motor_temp) * 0.1f;
        } else {
            return false;
        }

        feedback_.timestamp_ms = timestamp_ms;
        ++feedback_.sequence;
        feedback_.valid = true;
        return true;
    }

    bool online(uint32_t now_ms, uint32_t timeout_ms = 200U) const noexcept {
        return feedback_.valid && ((now_ms - feedback_.timestamp_ms) <= timeout_ms);
    }

    CanFrame makeTorqueFrame(float torque_nm) const noexcept {
        if (!std::isfinite(torque_nm)) {
            return packInt32(CommandPacketId::SetCurrent, 0);
        }
        torque_nm = std::clamp(torque_nm, -max_tor_, max_tor_);
        const float current_a = sign_reversed_ * std::clamp(torque_nm / kt_rough_, -max_current_, max_current_);
        const auto current_ma = static_cast<int32_t>(std::round(current_a * 1000.0f));
        return packInt32(CommandPacketId::SetCurrent, current_ma);
    }

    CanFrame makeVelocityFrame(float vel_rad_s) const noexcept {
        if (!std::isfinite(vel_rad_s)) {
            return packInt32(CommandPacketId::SetRpm, 0);
        }
        vel_rad_s = sign_reversed_ * std::clamp(vel_rad_s, -max_vel_, max_vel_);
        const float rpm = vel_rad_s * 60.0f / (2.0f * std::numbers::pi_v<float>);
        const auto erpm = static_cast<int32_t>(std::round(rpm * static_cast<float>(pole_pairs_)));
        return packInt32(CommandPacketId::SetRpm, erpm);
    }

    CanFrame makePositionFrame(float pos_rad) const noexcept {
        if (!std::isfinite(pos_rad)) {
            return packInt32(CommandPacketId::SetPos, 0);
        }
        const float deg = sign_reversed_ * pos_rad * (180.0f / std::numbers::pi_v<float>);
        const auto scaled = static_cast<int32_t>(std::round(deg * 1000000.0f));
        return packInt32(CommandPacketId::SetPos, scaled);
    }

    const Feedback& feedback() const noexcept { return feedback_; }
    uint8_t motorId() const noexcept { return motor_id_; }

private:
    static constexpr int16_t readBigEndianI16(uint8_t high, uint8_t low) noexcept {
        return static_cast<int16_t>((static_cast<uint16_t>(high) << 8U) | low);
    }

    static constexpr int32_t readBigEndianI32(const uint8_t* d) noexcept {
        const uint32_t raw = (static_cast<uint32_t>(d[0]) << 24U) |
                             (static_cast<uint32_t>(d[1]) << 16U) |
                             (static_cast<uint32_t>(d[2]) << 8U) |
                             static_cast<uint32_t>(d[3]);
        return static_cast<int32_t>(raw);
    }

    CanFrame packInt32(CommandPacketId cmd, int32_t value) const noexcept {
        const auto uval = static_cast<uint32_t>(value);
        CanFrame frame{
            .id = static_cast<uint32_t>(motor_id_) | (static_cast<uint32_t>(cmd) << 8U),
            .extended = true,
            .length = 4U,
            .data = {},
        };
        frame.data[0] = static_cast<uint8_t>((uval >> 24U) & 0xFFU);
        frame.data[1] = static_cast<uint8_t>((uval >> 16U) & 0xFFU);
        frame.data[2] = static_cast<uint8_t>((uval >> 8U) & 0xFFU);
        frame.data[3] = static_cast<uint8_t>(uval & 0xFFU);
        return frame;
    }

    uint8_t motor_id_{1U};
    int pole_pairs_{21};
    float kt_rough_{0.064f};
    float max_vel_{60.0f};
    float max_tor_{1.5f};
    float max_current_{43.0f};
    float encoder_zero_point_{0.0f};
    float sign_reversed_{1.0f};
    bool auto_set_zero_point_{false};
    bool multi_turn_enabled_{false};

    bool first_pos_update_{true};
    int32_t total_turns_{0};
    float last_raw_pos_deg_{0.0f};
    Feedback feedback_{};
};

} // namespace device
