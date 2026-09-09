#pragma once

#include <cstdint>

/*
 上下位机消息契约（消息 ID 与方向）。

 本文件与 wire_messages.hpp 是下位机固件和上位机 ROS2 节点的唯一真源，
 两端共用同一份源码，不要各自手抄。零依赖：只用标准头，不含任何 HAL /
 固件类型，可直接编译进 Linux 上位机程序。

 帧格式（由 frame_codec.hpp / stream_*.hpp 实现，此处仅说明）：
     raw  = message_id(1) + payload + crc16_ccitt_false(2, 小端)
     wire = COBS(raw) + 0x00
 CRC 覆盖 message_id + payload。

 ID 空间是平坦的单一空间，方向由 direction() 固定，不编码在 ID 的位里。
 收到方向不符的帧一律丢弃（上位机不该发遥测下来，下位机不该发命令上去）。

 区段划分（扩展时按区段取号）：
     0x01 - 0x04  已用：底盘 / 各族电机命令
     0x05 - 0x1F  预留：执行器命令        (host -> dev)
     0x20 - 0x3F  预留：配置 / 握手       (双向)
     0x40 - 0x5F  遥测                   (dev -> host)，新增遥测一律进这里
     0x60 - 0xFF  预留
*/

namespace protocol{

enum class MessageId : std::uint8_t{
    // host -> dev
    chassis_vel_cmd = 0x01U,
    dji_motor_cmd   = 0x02U,
    dm_motor_cmd    = 0x03U,
    rs_motor_cmd    = 0x04U,

    // dev -> host
    laser_distance = 0x40U,
    motor_state = 0x41U,
    imu_state   = 0x42U,
    link_stats  = 0x43U
};

enum class MessageDirection : std::uint8_t{
    unknown,
    host_to_device,
    device_to_host
};

constexpr MessageDirection direction(MessageId id) noexcept{
    switch(id){
        case MessageId::chassis_vel_cmd:
        case MessageId::dji_motor_cmd:
        case MessageId::dm_motor_cmd:
        case MessageId::rs_motor_cmd:
            return MessageDirection::host_to_device;

        case MessageId::laser_distance:
        case MessageId::motor_state:
        case MessageId::imu_state:
        case MessageId::link_stats:
            return MessageDirection::device_to_host;
    }
    return MessageDirection::unknown;
}

constexpr bool isHostToDevice(MessageId id) noexcept{
    return direction(id) == MessageDirection::host_to_device;
}

constexpr bool isDeviceToHost(MessageId id) noexcept{
    return direction(id) == MessageDirection::device_to_host;
}

// 电机控制模式的线上编码，与 device::MotorCommandMode 的枚举顺序一一对应。
// 固件侧必须先用 isValidMotorMode() 校验再转换。
enum class WireMotorMode : std::uint8_t{
    torque            = 0U,
    velocity          = 1U,
    position          = 2U,
    position_velocity = 3U,
    mit               = 4U
};

inline constexpr std::uint8_t wire_motor_mode_count = 5U;

constexpr bool isValidMotorMode(std::uint8_t mode) noexcept{
    return mode < wire_motor_mode_count;
}

// 电机类型断言的通配值：填这个表示“不校验类型”，方便手工调试。
inline constexpr std::uint8_t any_motor_type = 0xFFU;

/*
 电机类型的线上编码。

 按“消息 ID 所决定的电机族”来解释：dji_motor_cmd 的 motor_type 用
 WireDjiMotorType，dm_motor_cmd 用 WireDmMotorType，依此类推。

 类型在固件里是构造期配置，上位机不该每帧去改它，所以这个字段在下位机
 只当“断言”用：固件校验它和被路由电机的实配类型是否一致，不一致就拒收
 并计数。上位机配置写错时能立刻暴露，而不是悄悄控错电机。
 填 any_motor_type 可跳过校验。

 数值与固件侧 device::{DjiMotor,DmMotor,RsMotor}::Type 一一对应，
 robot/link/motor_route.hpp 里有 static_assert 卡住两者不许漂移。
*/
enum class WireDjiMotorType : std::uint8_t{
    gm6020         = 0U,
    gm6020_voltage = 1U,
    m3508          = 2U,
    m2006          = 3U
};

enum class WireDmMotorType : std::uint8_t{
    dm_j4310_2ec = 0U,
    dm_j4340_2ec = 1U
};

enum class WireRsMotorType : std::uint8_t{
    rs01 = 0U,
    rs05 = 1U
};

}
