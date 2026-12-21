#pragma once

#include "app/data_hub.hpp"
#include "app/motor_adapter.hpp"
#include "components/control/pid.hpp"
#include "devices/motors/dji_motor.hpp"

#include <array>
#include <cstdint>

namespace app {

enum class ChassisType : uint8_t {
    Mecanum,
    Omni4,
};

struct ChassisConfig {
    ChassisType type{ChassisType::Mecanum};
    float wheel_radius_m{0.076f};
    float half_wheel_base_m{0.2f};
    float half_wheel_track_m{0.2f};
    float max_wheel_vel_rad_s{40.0f};
};

struct WheelPidConfig {
    double kp{0.5};
    double ki{0.0};
    double kd{0.0};
    double max_torque_nm{3.0};
    double integral_limit{0.0};
};

class ChassisController final {
public:
    using DjiNode = MotorNode<device::DjiMotor>;
    using Wheels = std::array<DjiNode, kChassisWheelCount>;

    ChassisController(const ChassisConfig& config, const WheelPidConfig& gain) noexcept;

    void process(uint32_t now_ms, const ControlInputSnapshot& input, Wheels& wheels) noexcept;

private:
    bool calculateTargets(const ChassisVelCmd& cmd, std::array<float, 4U>& targets) const noexcept;

    ChassisConfig config_{};
    std::array<control::PidCalculator, 4U> pid_{};
    uint32_t last_update_ms_{0U};
    bool has_updated_{false};
};

} // namespace app
