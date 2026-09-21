#include "robot/telemetry/telemetry_hub.hpp"

namespace robot::telemetry{
    bool TelemetryHub::init() noexcept{
        for(auto& motor : motors_){
            if(!motor.init()){
                return false;
            }
        }
        return imu_.init() && laser_.init();
    }
    bool TelemetryHub::publishMotor(MotorSlot slot, const messaging::Sample<MotorState>& sample) noexcept{
        const std::size_t index = toIndex(slot);
        if(index >= motors_.size()){
            return false;
        }
        return motors_[index].publish(sample);
    }
    bool TelemetryHub::publishImu(const messaging::Sample<ImuState>& sample) noexcept{
        return imu_.publish(sample);
    }
    bool TelemetryHub::publishLaser(const messaging::Sample<LaserDistance>& sample) noexcept{
        return laser_.publish(sample);
    }
    bool TelemetryHub::readMotor(MotorSlot slot, messaging::Sample<MotorState>& sample) noexcept{
        const std::size_t index = toIndex(slot);
        if(index >= motors_.size()){
            return false;
        }
        return motors_[index].read(sample);
    }
    bool TelemetryHub::readImu(messaging::Sample<ImuState>& sample) noexcept{
        return imu_.read(sample);
    }
    bool TelemetryHub::readLaser(messaging::Sample<LaserDistance>& sample) noexcept{
        return laser_.read(sample);
    }

}