#pragma once

#include "devices/motors/robostride/rs_motor.hpp"
#include "devices/motors/dm/dm_motor.hpp"
#include "robot/motor/motor.hpp"
#include "robot/data/control_input_hub.hpp"

namespace robot::arm{
    struct ArmMotors{
        motor::Motor<device::DmMotor> joint1;   // DM4310
        motor::Motor<device::RsMotor> joint2;   // RS01,ID为0x03
        motor::Motor<device::RsMotor> joint3;   // RS05,ID为0x01
    };

    class ArmController{
    public:
        ArmController(ArmMotors& motors) noexcept
            : motors_(motors) {}

        ArmController(const ArmController&) = delete;
        ArmController& operator=(const ArmController&) = delete;

        void process(std::uint32_t now_ms, const data::ControlInputSnapshot& input) noexcept;
    private:
        ArmMotors& motors_;
    };
}