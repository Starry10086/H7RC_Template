#pragma once

#include "components/protocol/message_ids.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

/*
 上下位机消息契约（payload 线上布局）。

 与 message_ids.hpp 一起构成两端唯一真源，上位机 ROS2 节点 include 本文件
 即可收发，无需重写解析器。零依赖：只用标准头。

 ============================================================================
 packed 结构体访问规则 —— 必须遵守，否则会真的出问题
 ============================================================================
 1. 只用 std::memcpy 在字节缓冲区和结构体之间“整体”搬运。
 2. 绝不把 payload 指针 reinterpret_cast 成结构体指针再解引用。
    （严格别名 UB；本工程 release 是 -O3，GCC 会利用它优化出错。）
 3. 绝不取 packed 成员的地址、也不绑引用。
    （-Waddress-of-packed-member 默认开启，本工程带 -Werror，会直接编译失败。）
 4. 每个结构体都配 static_assert(sizeof(...))，卡住布局漂移。

 下面每条消息的 encode()/parse() 内联函数已经把规则 1-3 封死了：调用方
 永远不碰裸字节，也就没机会违规。请一律走这些函数，不要自己拼 memcpy。

 注：packed 在这里同时也是对 Cortex-M7 的保护——VLDR 要求 4 字节对齐，
 加了 packed 后 GCC 会按字节访问；反倒是不加 packed 去 cast 未对齐缓冲区
 才会 HardFault。

 ============================================================================
 字节序
 ============================================================================
 所有多字节字段都是小端；float 按 IEEE754 位模式原样搬运。
 依赖两端同为小端 IEEE754：Cortex-M7 小端 + x86-64/ARM64 Linux 小端，成立。
 下面的 static_assert 会在不成立的平台上编译失败。
*/

namespace protocol{

static_assert(sizeof(float) == 4U,
              "线上 float 约定为 4 字节 IEEE754");

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "线上协议约定小端；大端平台需要显式字节交换");
#endif

// 0x01 laser_distance : dev -> host
struct [[gnu::packed]] LaserDistanceWire{
    std::uint32_t distance_mm;
};
static_assert(sizeof(LaserDistanceWire) == 4U);

// 0x02 chassis_vel_cmd : host -> dev
struct [[gnu::packed]] ChassisVelCmdWire{
    float vx_m_s;       // 前进为正
    float vy_m_s;       // 向左为正
    float omega_rad_s;  // 逆时针为正
};
static_assert(sizeof(ChassisVelCmdWire) == 12U);

// 0x03 / 0x04 / 0x05 motor cmd : host -> dev
// 三个电机族共用同一套布局，只有消息 ID 不同。一帧一个电机。
struct [[gnu::packed]] MotorCmdWire{
    std::uint8_t  can_bus;     // 电机挂在哪条 CAN：1 / 2 / 3
    std::uint16_t bus_id;      // 真实总线 ID（DJI 0x201.., DM 0x01, RS 0x03）
    std::uint8_t  motor_type;  // 类型断言，any_motor_type(0xFF) = 不校验
    std::uint8_t  mode;        // WireMotorMode
    float pos_rad;
    float vel_rad_s;
    float torque_nm;           // MIT 模式下是前馈力矩
    float kp;
    float kd;
};
static_assert(sizeof(MotorCmdWire) == 25U);

// 0x40 motor_state : dev -> host
struct [[gnu::packed]] MotorStateWire{
    std::uint8_t  can_bus;
    std::uint16_t bus_id;
    float pos_rad;
    float vel_rad_s;
    float torque_nm;
    float temperature_c;
    std::uint32_t fault_code;  // 0 表示无故障
};
static_assert(sizeof(MotorStateWire) == 23U);

// 0x41 imu_state : dev -> host
struct [[gnu::packed]] ImuStateWire{
    float accel_x_m_s2;
    float accel_y_m_s2;
    float accel_z_m_s2;
    float gyro_x_rad_s;
    float gyro_y_rad_s;
    float gyro_z_rad_s;
    std::uint32_t fault_code;
};
static_assert(sizeof(ImuStateWire) == 28U);

// 0x42 link_stats : dev -> host（链路诊断，正常情况应长期全 0）
// 计数器饱和在 0xFFFF，不回卷，方便上位机判断“有没有发生过”。
struct [[gnu::packed]] LinkStatsWire{
    std::uint16_t crc_error;
    std::uint16_t cobs_error;
    std::uint16_t frame_too_long;
    std::uint16_t unknown_id;
    std::uint16_t bad_length;
    std::uint16_t bad_field;
    std::uint16_t route_miss;
    std::uint16_t tx_dropped;
};
static_assert(sizeof(LinkStatsWire) == 16U);

// ===========================================================================
// 数值合理性校验
//
// 解析出来的 float 有可能是 NaN / Inf（线路误码碰巧过了 CRC，或上位机自己
// 算出了 NaN）。这种值一旦进到 PID 或电机命令里会污染整条控制链——NaN 参与
// 任何比较都为假，限幅逻辑会被绕过。所以命令类消息在下发前必须先过这一关。
//
// 两端都可以用：上位机在发送前自检，固件在收到后拒收（计入 bad_field）。
// ===========================================================================

inline bool isFiniteValue(float value) noexcept{
    return std::isfinite(value);
}

inline bool isSane(const ChassisVelCmdWire& value) noexcept{
    return isFiniteValue(value.vx_m_s) &&
           isFiniteValue(value.vy_m_s) &&
           isFiniteValue(value.omega_rad_s);
}

inline bool isSane(const MotorCmdWire& value) noexcept{
    return isValidMotorMode(value.mode) &&
           isFiniteValue(value.pos_rad) &&
           isFiniteValue(value.vel_rad_s) &&
           isFiniteValue(value.torque_nm) &&
           isFiniteValue(value.kp) &&
           isFiniteValue(value.kd);
}

// ===========================================================================
// 线上消息白名单
//
// encode()/parse() 是模板，但绝不能是“无约束”的模板：那样 encode(some_int, …)
// 也能编译过去，然后 memcpy 一堆垃圾上线——正是这套设计要防的事。
//
// 所以用这个白名单把模板限制在真正的线上结构体上。加新消息时在这里加一行，
// 名单外的类型调用 encode/parse 会直接编译失败。
// ===========================================================================

template<typename T>
inline constexpr bool is_wire_message = false;

template<> inline constexpr bool is_wire_message<LaserDistanceWire> = true;
template<> inline constexpr bool is_wire_message<ChassisVelCmdWire> = true;
template<> inline constexpr bool is_wire_message<MotorCmdWire>      = true;
template<> inline constexpr bool is_wire_message<MotorStateWire>    = true;
template<> inline constexpr bool is_wire_message<ImuStateWire>      = true;
template<> inline constexpr bool is_wire_message<LinkStatsWire>     = true;

template<typename T>
concept WireMessage = is_wire_message<T>;

// ===========================================================================
// encode / parse
//
// encode(): 把结构体整体 memcpy 进 destination，要求容量足够。
// parse():  要求 payload_size 与该消息期望值“完全相等”，否则返回 false。
//           长度不等就拒收是刻意的，见 message_ids.hpp 的说明。
//
// 两者都只做整体 memcpy，不 cast 缓冲区指针、不取成员地址——packed 访问规则
// 就是靠这两个函数封死的，调用方一律走它们，不要自己拼 memcpy。
// ===========================================================================

template<WireMessage Wire>
inline bool encode(const Wire& value,
                   std::uint8_t* destination,
                   std::size_t capacity,
                   std::size_t& written) noexcept{
    written = 0U;
    if(destination == nullptr || capacity < sizeof(Wire)){
        return false;
    }

    std::memcpy(destination, &value, sizeof(Wire));
    written = sizeof(Wire);
    return true;
}

template<WireMessage Wire>
inline bool parse(const std::uint8_t* payload,
                  std::size_t payload_size,
                  Wire& value) noexcept{
    if(payload == nullptr || payload_size != sizeof(Wire)){
        return false;
    }

    std::memcpy(&value, payload, sizeof(Wire));
    return true;
}

}
