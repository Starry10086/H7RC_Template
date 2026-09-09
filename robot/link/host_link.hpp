#pragma once

#include "components/protocol/message_ids.hpp"
#include "components/protocol/stream_decoder.hpp"
#include "components/protocol/stream_encoder.hpp"
#include "platform/stm32/usb_cdc.hpp"
#include "robot/link/motor_route.hpp"
#include "robot/robot_topics.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

/*
 上位机链路：USB CDC 上的 COBS 帧收发与按消息 ID 分发。

 RX: UsbCdc 的 SPSC 环 -> StreamDecoder -> RX 表校验分发 -> 现有 Topic
 TX: 现有 StateTopic -> TX 表按周期组帧 -> StreamEncoder -> UsbCdc 双缓冲

 命令是 publish 进现有的 CommandTopic，所以自动继承了
 motor_command_guard.hpp 里 readFresh() 的超时语义：USB 断开或上位机停发
 超过 100 ms，电机命令自然过期变成零命令。不需要额外写失效保护。

 加新消息的步骤（这就是扩展点）：
   1. components/protocol/message_ids.hpp   加枚举值 + payload 尺寸
   2. components/protocol/wire_messages.hpp 加 packed 结构体 + encode/parse
   3. 本文件对应的 .cpp 里，往 rx_table / tx_table 加一行 + 一个静态函数
   4. 上位机 git submodule update，契约自动同步
 传输层、构建脚本、其它消息都不用碰。
*/

namespace robot::link{

// 每个主循环最多从 RX 环取这么多字节。限额是为了不让一次突发的 USB 数据
// 抢掉 1 kHz 电机 TX 的时间片，做法与 device::MTL1Config::rx_budget_bytes 一致。
inline constexpr std::size_t rx_budget_bytes = 256U;

// 遥测推送周期
inline constexpr std::uint32_t laser_tx_period_ms       = 20U;   // 50 Hz
inline constexpr std::uint32_t motor_state_tx_period_ms = 10U;   // 100 Hz
inline constexpr std::uint32_t imu_tx_period_ms         = 5U;    // 200 Hz
inline constexpr std::uint32_t link_stats_tx_period_ms  = 500U;  // 2 Hz

// 直控仲裁窗口：底盘轮收到 0x03 直控命令后，这段时间内速度环不覆盖它。
// 与 robot_topics.hpp 的 motor_command_timeout_ms 取同一个值，让“命令过期”
// 和“交还控制权”这两件事同时发生。
inline constexpr std::uint32_t wheel_direct_hold_ms = motor_command_timeout_ms;

// 链路诊断计数器。饱和在 0xFFFF 不回卷，方便上位机判断“到底有没有发生过”。
struct LinkCounters{
    std::uint16_t crc_error{0U};
    std::uint16_t cobs_error{0U};
    std::uint16_t frame_too_long{0U};
    std::uint16_t unknown_id{0U};
    std::uint16_t bad_length{0U};
    std::uint16_t bad_field{0U};
    std::uint16_t route_miss{0U};
    std::uint16_t tx_dropped{0U};
};

class HostLink final{
public:
    HostLink(platform::UsbCdc& usb, RobotTopics& topics) noexcept;

    HostLink(const HostLink&) = delete;
    HostLink& operator=(const HostLink&) = delete;

    // 收：取字节喂解码器，整帧就校验并分发。
    void processRx(std::uint32_t now_ms) noexcept;

    // 发：遍历 TX 表，到周期的组帧塞进 UsbCdc 的发送缓冲。
    // 注意这里只负责“组帧入队”，真正推给 USB 的是 UsbCdc::processTx()。
    void processTx(std::uint32_t now_ms) noexcept;

    /*
     底盘轮直控掩码：bit0..bit3 对应 lf/rf/rb/lb。

     置位的轮子说明上位机正在用 0x03 直接给力矩，速度环这一拍应当跳过它、
     不要覆盖。上位机停发后窗口自然过期，速度环无缝接回控制。

     不这么做的话，0x03 直控底盘轮会被 WheelVelController 每拍无条件覆盖，
     表现为“命令发下去了但完全没作用”。
    */
    std::uint8_t wheelDirectMask(std::uint32_t now_ms) const noexcept;

    const LinkCounters& counters() const noexcept { return counters_; }

private:
    // 加新消息就是往这两张表加一行。方向由 message_ids.hpp 的 direction()
    // 固定，processRx/processTx 会拒绝方向不符的表项。
    // 这里不再单列 payload_size：长度校验由 protocol::parse() 按
    // sizeof(Wire) 做，是唯一权威。表里再抄一份只会多一个能抄错的地方。
    struct RxEntry{
        protocol::MessageId id;
        void (*handle)(HostLink&, const std::uint8_t*, std::size_t, std::uint32_t) noexcept;
    };

    struct TxEntry{
        protocol::MessageId id;
        std::uint32_t period_ms;
        void (*emit)(HostLink&, std::uint32_t) noexcept;
    };

    // 加消息时改这两个数字，编译器会替你确认表和计时数组同步。
    static constexpr std::size_t rx_entry_count = 4U;
    static constexpr std::size_t tx_entry_count = 4U;

    static const std::array<RxEntry, rx_entry_count> rx_table;
    static const std::array<TxEntry, tx_entry_count> tx_table;

    // ---- RX 处理函数（每条 host->dev 消息一个）----
    static void handleChassisVelCmd(HostLink&, const std::uint8_t*, std::size_t, std::uint32_t) noexcept;
    static void handleDjiMotorCmd(HostLink&, const std::uint8_t*, std::size_t, std::uint32_t) noexcept;
    static void handleDmMotorCmd(HostLink&, const std::uint8_t*, std::size_t, std::uint32_t) noexcept;
    static void handleRsMotorCmd(HostLink&, const std::uint8_t*, std::size_t, std::uint32_t) noexcept;

    // ---- TX 组帧函数（每条 dev->host 消息一个）----
    static void emitLaserDistance(HostLink&, std::uint32_t) noexcept;
    static void emitMotorState(HostLink&, std::uint32_t) noexcept;
    static void emitImuState(HostLink&, std::uint32_t) noexcept;
    static void emitLinkStats(HostLink&, std::uint32_t) noexcept;

    void dispatchFrame(const protocol::FrameView& frame, std::uint32_t now_ms) noexcept;
    void accountDecodeStatus(protocol::StreamDecodeStatus status) noexcept;

    // 三个电机族共用的处理逻辑，只有消息 ID 不同。
    void handleMotorCmd(protocol::MessageId id,
                        const std::uint8_t* payload,
                        std::size_t payload_size,
                        std::uint32_t now_ms) noexcept;

    // 组帧 + 入队。payload 由调用方用 wire_messages 的 encode() 填好。
    bool sendFrame(protocol::MessageId id,
                   const std::uint8_t* payload,
                   std::size_t payload_size) noexcept;

    // 把一个 MotorState 话题按 (can_bus, bus_id) 发成一帧。
    void sendMotorState(const MotorRoute& route) noexcept;

    static void bump(std::uint16_t& counter) noexcept{
        if(counter != 0xFFFFU){
            ++counter;
        }
    }

    platform::UsbCdc& usb_;
    RobotTopics& topics_;
    MotorRouteTable routes_;

    protocol::StreamDecoder decoder_{};
    protocol::StreamEncoder encoder_{};

    LinkCounters counters_{};

    // 每条 TX 消息上次发送的时间，与 tx_table 一一对应、按同一下标访问。
    std::array<std::uint32_t, tx_entry_count> last_tx_ms_{};
    // USB 每次重新配置后先建立发送计时基准，避免所有周期帧在同一拍突发。
    bool tx_schedule_initialized_{false};

    // 每个底盘轮上次收到直控命令的时间；valid 为 false 表示从没收到过。
    std::array<std::uint32_t, wheel_count> wheel_direct_ms_{};
    std::array<bool, wheel_count> wheel_direct_valid_{};
};

}
