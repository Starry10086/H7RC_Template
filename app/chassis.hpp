#pragma once

#include "app/data_hub.hpp"
#include "app/motor_adapter.hpp"
#include "app/robot_config.hpp"
#include "components/control/pid.hpp"
#include "devices/motors/dji_motor.hpp"

#include <array>
#include <cstdint>

namespace app {

class ChassisController final {
public:
    using Wheels = std::array<DjiMotor, kChassisWheelCount>;

    ChassisController(const ChassisConfig& config, const WheelPidConfig& gain) noexcept;

    void process(uint32_t now_ms, const ControlInputSnapshot& input, Wheels& wheels) noexcept;

private:
    bool calculateTargets(const ChassisVelCmd& cmd, std::array<float, 4U>& targets) const noexcept;

    ChassisConfig config_{};
    bool config_valid_{false};
    float omni_rot_arm_m_{0.0f};
    std::array<control::PidCalculator, 4U> pid_{};
    uint32_t last_update_ms_{0U};
    bool has_updated_{false};
};

} // namespace app
