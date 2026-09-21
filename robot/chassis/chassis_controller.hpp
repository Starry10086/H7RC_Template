#pragma once

#include "components/pid/pid.hpp"
#include "devices/motors/dji/dji_motor.hpp"
#include "robot/chassis/chassis_types.hpp"
#include "robot/control/control_input_hub.hpp"
#include "robot/motor/motor.hpp"
#include "robot/motor/motor_slot.hpp"

#include <array>
#include <cstdint>

namespace robot::chassis{
    using Dji = motor::Motor<device::DjiMotor>;
    // 固定顺序：0=左前，1=右前，2=右后，3=左后。
    // ControlInputSnapshot 的前四个电机槽位使用相同顺序。
    using Wheels = std::array<Dji, 4U>;

    struct WheelPidConfig{
        double kp{0.5};
        double ki{0.0};
        double kd{0.0};

        double max_torque_nm{3.0};
        double integral_limit{0.0};
    };

    class ChassisController final{
        using Pid = pid::PidCalculator;
    public:
        ChassisController(const ChassisConfig& config, const WheelPidConfig& gain) noexcept;
        void process(std::uint32_t now_ms,
                     const control::ControlInputSnapshot& input,
                     Wheels& wheels) noexcept;
    private:
        bool calculateTargets(const ChassisVelCmd& cmd, std::array<float, 4U>& targets) const noexcept;
        ChassisConfig config_{};
        std::array<Pid, 4U> pid_{};

        std::uint32_t last_update_ms_{0U};
        bool has_updated_{false};
    };
}