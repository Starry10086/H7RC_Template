#include "robot/control/control_input_hub.hpp"

namespace robot::control{
    bool ControlInputHub::init() noexcept{
        if(!chassis_.init()){
            return false;
        }

        for(auto& motor : motors_){
            if(!motor.init()){
                return false;
            }
        }
        
        return true;
    }

    bool ControlInputHub::publishChassis(const ChassisVelCmd& cmd, std::uint32_t timestamp_ms) noexcept{
        messaging::Sample<ChassisVelCmd> sample{
            .value = cmd,
            .timestamp_ms = timestamp_ms,
            .sequence = ++chassis_sequence_
        };
        return chassis_.publish(sample);
    }
    bool ControlInputHub::publishMotor(MotorSlot slot, const MotorCommand& cmd, std::uint32_t timestamp_ms) noexcept{
        const std::size_t index = toIndex(slot);
        if(index >= motors_.size()){
            return false;
        }

        messaging::Sample<MotorCommand> sample{
            .value = cmd,
            .timestamp_ms = timestamp_ms,
            .sequence = ++motors_sequence_[index]
        };

        return motors_[index].publish(sample);
    }
    bool ControlInputHub::snapshot(ControlInputSnapshot& output)  noexcept{
        output = {};

        output.chassis_valid = chassis_.read(output.chassis);
        for(std::size_t i = 0U; i < motors_.size(); ++i){
            output.motors_valid[i] = motors_[i].read(output.motors[i]);
        }
        return true;
    }

}