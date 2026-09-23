#include "robot/mechanisms/arm/arm.hpp"

namespace robot::arm{
    void ArmController::process(std::uint32_t now_ms, const data::ControlInputSnapshot& input) noexcept{
        const auto apply_mit = [&](motor::MotorSlot slot, auto& motor){
            motor.clearCommand();
            const std::size_t index = static_cast<std::size_t>(slot);
            if(!input.motors_valid[index]){
                return;
            }
            const auto& sample = input.motors[index];
            if(sample.value.mode != device::MotorCommandMode::Mit){
                return;
            }
            motor.setCommand(sample.value, sample.timestamp_ms);
        };

        apply_mit(motor::MotorSlot::joint1, motors_.joint1);
        apply_mit(motor::MotorSlot::joint2, motors_.joint2);
        apply_mit(motor::MotorSlot::joint3, motors_.joint3);
    }
};