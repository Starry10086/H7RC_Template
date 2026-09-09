#pragma once

#include "components/messaging/command_topic.hpp"
#include "components/protocol/message_ids.hpp"
#include "devices/motors/dji/dji_motor.hpp"
#include "devices/motors/dm/dm_motor.hpp"
#include "devices/motors/motor_command.hpp"
#include "devices/motors/robostride/rs_motor.hpp"
#include "robot/robot_topics.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

/*
 电机命令路由：把上位机给的“总线地址”映射到工程里现有的 CommandTopic。

 寻址用 (message_id, can_bus, bus_id)：
   - message_id 决定电机族（DJI / DM / RS），也决定 motor_type 怎么解释
   - can_bus    电机挂在哪条 CAN（1/2/3）
   - bus_id     真实总线 ID，2 字节（DJI 的 0x201 已经超过 255）

 CanBus 类本身没有总线编号（只有 handle()），也不需要加——can_bus 只是
 地址键的一部分，路由目标是 CommandTopic 而不是总线对象本身。

 以后电机换总线 / 换 ID / 加电机，只改下面 buildMotorRoutes() 里的表。
*/

namespace robot::link{

// 线上电机类型编码必须与固件枚举一一对应，否则类型断言会形同虚设。
// 这几条断言就是防止哪天有人往固件枚举中间插了一个值却忘了同步上位机。
static_assert(static_cast<std::uint8_t>(device::DjiMotor::Type::GM6020) ==
              static_cast<std::uint8_t>(protocol::WireDjiMotorType::gm6020));
static_assert(static_cast<std::uint8_t>(device::DjiMotor::Type::GM6020_VOLTAGE) ==
              static_cast<std::uint8_t>(protocol::WireDjiMotorType::gm6020_voltage));
static_assert(static_cast<std::uint8_t>(device::DjiMotor::Type::M3508) ==
              static_cast<std::uint8_t>(protocol::WireDjiMotorType::m3508));
static_assert(static_cast<std::uint8_t>(device::DjiMotor::Type::M2006) ==
              static_cast<std::uint8_t>(protocol::WireDjiMotorType::m2006));

static_assert(static_cast<std::uint8_t>(device::DmMotor::Type::DM_J4310_2EC) ==
              static_cast<std::uint8_t>(protocol::WireDmMotorType::dm_j4310_2ec));
static_assert(static_cast<std::uint8_t>(device::DmMotor::Type::DM_J4340_2EC) ==
              static_cast<std::uint8_t>(protocol::WireDmMotorType::dm_j4340_2ec));

static_assert(static_cast<std::uint8_t>(device::RsMotor::Type::RS01) ==
              static_cast<std::uint8_t>(protocol::WireRsMotorType::rs01));
static_assert(static_cast<std::uint8_t>(device::RsMotor::Type::RS05) ==
              static_cast<std::uint8_t>(protocol::WireRsMotorType::rs05));

// 线上控制模式编码必须与 device::MotorCommandMode 一一对应。
static_assert(static_cast<std::uint8_t>(device::MotorCommandMode::Torque) ==
              static_cast<std::uint8_t>(protocol::WireMotorMode::torque));
static_assert(static_cast<std::uint8_t>(device::MotorCommandMode::Velocity) ==
              static_cast<std::uint8_t>(protocol::WireMotorMode::velocity));
static_assert(static_cast<std::uint8_t>(device::MotorCommandMode::Position) ==
              static_cast<std::uint8_t>(protocol::WireMotorMode::position));
static_assert(static_cast<std::uint8_t>(device::MotorCommandMode::PositionVelocity) ==
              static_cast<std::uint8_t>(protocol::WireMotorMode::position_velocity));
static_assert(static_cast<std::uint8_t>(device::MotorCommandMode::Mit) ==
              static_cast<std::uint8_t>(protocol::WireMotorMode::mit));

// 底盘轮在 wheel_direct_mask 里的位序，与 Robot 内部 lf/rf/rb/lb 的数组顺序一致。
enum class WheelIndex : std::uint8_t{
    left_front  = 0U,
    right_front = 1U,
    right_back  = 2U,
    left_back   = 3U
};

inline constexpr std::size_t wheel_count = 4U;

// 非底盘电机在 wheel_slot 里填这个，表示“它不是底盘轮，不参与掩码仲裁”。
inline constexpr std::uint8_t not_a_wheel = 0xFFU;

// 一条路由描述一个电机的全部链路信息：怎么寻址、命令往哪投、状态从哪读。
// 加/挪电机只改这张表，收命令和发遥测两条路径都跟着变。
struct MotorRoute{
    protocol::MessageId id;
    std::uint8_t  can_bus;
    std::uint16_t bus_id;
    std::uint8_t  expected_motor_type;
    std::uint8_t  wheel_slot;   // WheelIndex 的值，或 not_a_wheel
    messaging::CommandTopic<device::MotorCommand>* command_topic;
    messaging::StateTopic<device::MotorState>*     state_topic;
};

inline constexpr std::size_t motor_route_count = 6U;

using MotorRouteTable = std::array<MotorRoute, motor_route_count>;

/*
 路由表。取自 robot.cpp 里各电机的实际配置：
   - 底盘 4 个 DJI M3508 在 CAN2，反馈 0x201..0x204
   - dm4310 在 CAN2，命令 ID 0x01（反馈是 0x11，上位机用命令 ID 寻址）
   - rs01   在 CAN2，motor_id 0x03（host_id 0xFD）
*/
inline MotorRouteTable buildMotorRoutes(RobotTopics& topics) noexcept{
    constexpr auto dji = protocol::MessageId::dji_motor_cmd;
    constexpr auto dm  = protocol::MessageId::dm_motor_cmd;
    constexpr auto rs  = protocol::MessageId::rs_motor_cmd;

    constexpr auto m3508 =
        static_cast<std::uint8_t>(protocol::WireDjiMotorType::m3508);
    constexpr auto dm4310 =
        static_cast<std::uint8_t>(protocol::WireDmMotorType::dm_j4310_2ec);
    constexpr auto rs01 =
        static_cast<std::uint8_t>(protocol::WireRsMotorType::rs01);

    return MotorRouteTable{
        MotorRoute{dji, 2U, 0x201U, m3508,
                   static_cast<std::uint8_t>(WheelIndex::left_front),
                   &topics.chassis.left_front.command,
                   &topics.chassis.left_front.state},
        MotorRoute{dji, 2U, 0x202U, m3508,
                   static_cast<std::uint8_t>(WheelIndex::right_front),
                   &topics.chassis.right_front.command,
                   &topics.chassis.right_front.state},
        MotorRoute{dji, 2U, 0x203U, m3508,
                   static_cast<std::uint8_t>(WheelIndex::right_back),
                   &topics.chassis.right_back.command,
                   &topics.chassis.right_back.state},
        MotorRoute{dji, 2U, 0x204U, m3508,
                   static_cast<std::uint8_t>(WheelIndex::left_back),
                   &topics.chassis.left_back.command,
                   &topics.chassis.left_back.state},
        MotorRoute{dm, 2U, 0x001U, dm4310, not_a_wheel,
                   &topics.dm4310.command,
                   &topics.dm4310.state},
        MotorRoute{rs, 2U, 0x003U, rs01, not_a_wheel,
                   &topics.rs01.command,
                   &topics.rs01.state}
    };
}

// 查表。命中返回该条路由，否则返回 nullptr（调用方计 route_miss）。
inline const MotorRoute* findMotorRoute(const MotorRouteTable& routes,
                                        protocol::MessageId id,
                                        std::uint8_t can_bus,
                                        std::uint16_t bus_id) noexcept{
    for(const MotorRoute& route : routes){
        if(route.id == id &&
           route.can_bus == can_bus &&
           route.bus_id == bus_id){
            return &route;
        }
    }
    return nullptr;
}

}
