#pragma once

#include "devices/motors/dji/dji_command_group.hpp"
#include "devices/motors/dji/dji_motor.hpp"
#include "platform/stm32/can_bus.hpp"
#include "robot/motor/motor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace robot::motor_tx{
    class DjiGroupTx final{
    public:
        using Dji = motor::Motor<device::DjiMotor>;
        DjiGroupTx(platform::CanBus& bus,
                device::DjiCommandGroup group,
                std::array<const Dji*, 4U> motors) noexcept
        : bus_(bus)
        , group_(group)
        , motors_(motors) {}

        bool process(uint32_t now_ms) noexcept{
            std::array<std::int16_t ,4U> raw{};
            for(std::size_t i = 0U; i < motors_.size(); ++i){
                const Dji* motor = motors_[i];
                if(motor == nullptr){
                    continue;
                }
                const auto cmd = motor->output(device::MotorCommandMode::Torque, now_ms);
                raw[i] = motor->driver().encodeTorqueCommand(cmd.torque_nm);
            }
            return bus_.send(device::makeDjiCommandFrame(group_, raw));
        }

        bool sendZero() noexcept{
            return bus_.send(device::makeDjiCommandFrame(group_, std::array<std::int16_t,4U>{0,0,0,0}));
        }
    private:
        platform::CanBus& bus_;
        device::DjiCommandGroup group_;

        // 按 DJI 报文槽位排列， nullptr 表示该槽位没有电机。
       std::array<const Dji*, 4U> motors_{};
    };

}