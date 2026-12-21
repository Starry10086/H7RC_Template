#pragma once

#include "components/containers/ringbuf.h"
#include "FreeRTOS.h"
#include "semphr.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace bsp {

// USB CDC 字节流驱动：内置 RingBuf + FreeRTOS 信号量阻塞超时读写，
// 可直接 1:1 绑定为 micro-ROS custom transport (open/close/write/read)。
class UsbCdc final {
public:
    static constexpr std::size_t rx_capacity = 1024U;
    static constexpr std::size_t tx_chunk_capacity = 2048U;

    UsbCdc() noexcept;

    UsbCdc(const UsbCdc&) = delete;
    UsbCdc& operator=(const UsbCdc&) = delete;

    bool init() noexcept;

    bool configured() const noexcept;
    bool hostReady() const noexcept;
    void clearRx() noexcept;

    // 阻塞等待最多 timeout_ms 读取字节流（timeout_ms == 0 为非阻塞）
    std::size_t read(uint8_t* destination, std::size_t capacity, uint32_t timeout_ms) noexcept;

    // 阻塞发送完整字节流（自动分块并补 64B 整数倍 ZLP 短包）
    bool write(const uint8_t* data, std::size_t size, uint32_t timeout_ms) noexcept;

    // ISR 桥接回调
    void onConfigFromIsr() noexcept;
    void onDeconfigFromIsr() noexcept;
    void onControlLineStateFromIsr(uint16_t state) noexcept;
    std::size_t onReceiveFromIsr(const uint8_t* data, std::size_t size) noexcept;
    void onTransmitCompleteFromIsr() noexcept;

private:
    bool transmitPacket(const uint8_t* buf, uint16_t len, TickType_t wait_ticks) noexcept;

    std::array<uint8_t, rx_capacity> rx_pool_{};
    RingBuf_t rx_ring_{};
    std::array<uint8_t, tx_chunk_capacity> tx_buf_{};

    StaticSemaphore_t rx_sem_buf_{};
    StaticSemaphore_t tx_sem_buf_{};
    StaticSemaphore_t tx_mutex_buf_{};
    SemaphoreHandle_t rx_sem_{nullptr};
    SemaphoreHandle_t tx_sem_{nullptr};
    SemaphoreHandle_t tx_mutex_{nullptr};

    std::atomic<bool> configured_{false};
    std::atomic<bool> host_ready_{false};
    std::atomic<bool> reset_pending_{false};
};

} // namespace bsp
