#pragma once

#include "components/containers/spsc_ring_buffer.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <stdint.h>

namespace platform{

class UsbCdc{
public:
    static constexpr std::size_t rx_capacity = 1024U;
    // 双缓冲总容量为 2 x 2048 字节，避免 USB 正在发送上一块时新帧被丢弃。
    static constexpr std::size_t tx_capacity = 2048U;

    void onConfigFromIsr() noexcept;
    void onDeconfigFromIsr() noexcept;
    void onControlLineStateFromIsr(std::uint16_t state) noexcept;
    std::size_t onReceiveFromIsr(uint8_t* data, std::size_t size) noexcept;
    void onTransmitCompleteFromIsr() noexcept;

    bool popRxByte(uint8_t& byte) noexcept;
    std::size_t popRx(uint8_t* destination, std::size_t capacity) noexcept;
    bool appendTx(const uint8_t* data, std::size_t size) noexcept;
    void processTx() noexcept;
    bool configured() const noexcept;
    bool hostReady() const noexcept;
private:
    container::SpscRingBuffer<uint8_t, rx_capacity> rx_{};
    std::array<std::array<uint8_t, tx_capacity>, 2> tx_{};
    std::array<std::size_t, 2> tx_size_{};

    std::atomic_bool config_{false};
    std::atomic_bool host_ready_{false};
    std::atomic_bool tx_complete_{false};
    std::atomic_bool reset_pending_{false};

    uint8_t filling_index{0U};  // 主循环往哪搁缓存区写数据
    int8_t in_flight_index{-1}; // 哪个缓存区已经交给USB，当前正在发送，-1表示没有发送任务

    // 上一次传输的长度正好是端点包长的整数倍，需要补一个零长包收尾。
    // 只在主循环的 processTx() 里读写，不进中断，所以不用原子。
    bool zlp_pending{false};
};
}
