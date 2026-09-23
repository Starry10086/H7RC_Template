#pragma once

#include "components/messaging/latest_value.hpp"
#include "components/messaging/sample.hpp"
#include "devices/motors/motor_command.hpp"
#include "robot/mechanisms/chassis/chassis_types.hpp"
#include "robot/motor/motor_slot.hpp"

#include <array>
#include <cstdint>

namespace robot::data{
    using device::MotorCommand;
    using chassis::ChassisVelCmd;
    using motor::MotorSlot;
    using motor::motor_count;
    using motor::toIndex;

    struct ControlInputSnapshot{
        messaging::Sample<ChassisVelCmd> chassis{};
        bool chassis_valid{false};

        std::array<messaging::Sample<MotorCommand>, motor_count> motors{};
        std::array<bool, motor_count> motors_valid{};
    };

    class ControlInputHub final{
    public:
        bool init() noexcept;
        bool publishChassis(const ChassisVelCmd& cmd, std::uint32_t timestamp_ms) noexcept;
        bool publishMotor(MotorSlot slot, const MotorCommand& cmd, std::uint32_t timestamp_ms) noexcept;
        bool snapshot(ControlInputSnapshot& output) noexcept;
    private:
        messaging::LatestValue<messaging::Sample<ChassisVelCmd>> chassis_{};
        std::array<messaging::LatestValue<messaging::Sample<MotorCommand>>, motor_count> motors_{};

        std::uint32_t chassis_sequence_{0U};
        std::array<std::uint32_t, motor_count> motors_sequence_{};
    };
}