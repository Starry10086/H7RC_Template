#pragma once

#include "components/messaging/latest_value.hpp"
#include "components/messaging/sample.hpp"
#include "devices/imu/imu_state.hpp"
#include "devices/laser/laser_distance.hpp"
#include "devices/motors/motor_state.hpp"
#include "robot/motor/motor_slot.hpp"

#include <array>

namespace robot::telemetry{
    using device::ImuState;
    using device::MotorState;
    using device::LaserDistance;
    using motor::MotorSlot;
    using motor::motor_count;
    using motor::toIndex;

    class TelemetryHub final{
    public:
        bool init() noexcept;
        bool publishMotor(MotorSlot slot, const messaging::Sample<MotorState>& sample) noexcept;
        bool publishImu(const messaging::Sample<ImuState>& sample) noexcept;
        bool publishLaser(const messaging::Sample<LaserDistance>& sample) noexcept;

        bool readMotor(MotorSlot slot, messaging::Sample<MotorState>& sample) noexcept;
        bool readImu(messaging::Sample<ImuState>& sample) noexcept;
        bool readLaser(messaging::Sample<LaserDistance>& sample) noexcept;
    private:
        std::array<messaging::LatestValue<messaging::Sample<MotorState>>, motor_count> motors_{};
        messaging::LatestValue<messaging::Sample<ImuState>> imu_{};
        messaging::LatestValue<messaging::Sample<LaserDistance>> laser_{};
    };
}