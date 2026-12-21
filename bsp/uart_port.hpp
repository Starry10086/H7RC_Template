#pragma once

#include "bsp/dma_buffer.hpp"
#include "components/containers/ringbuf.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_uart.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace bsp {

struct UartPortConfig {
    bool enable_rx{true};
    bool enable_tx{false};
};

struct UartDmaStorage {
    static constexpr std::size_t rx_capacity = 512U;
    alignas(32) std::array<uint8_t, rx_capacity> rx{};
};

struct UartPortStats {
    uint32_t rx_bytes{0U};
    uint32_t rx_dropped_bytes{0U};
    uint32_t tx_bytes{0U};
    uint32_t framing_errors{0U};
    uint32_t noise_errors{0U};
    uint32_t overrun_errors{0U};
    uint32_t dma_errors{0U};
};

class UartPort final {
public:
    static constexpr std::size_t rx_dma_capacity = UartDmaStorage::rx_capacity;
    static constexpr std::size_t rx_ring_capacity = 1024U;

    UartPort(UART_HandleTypeDef& handle,
             UartDmaStorage& dma_storage,
             UartPortConfig config = {}) noexcept;

    UartPort(const UartPort&) = delete;
    UartPort& operator=(const UartPort&) = delete;

    bool init() noexcept;

    // timeout_ms == 0 为非阻塞读取；timeout_ms > 0 时若环形缓冲为空则等待 RX 中断信号量唤醒
    std::size_t read(uint8_t* destination, std::size_t capacity, uint32_t timeout_ms = 0U) noexcept;

    // 同步阻塞等待 UART TX DMA 完成（data 需位于 .dma_buffer）
    bool write(const uint8_t* data, uint16_t size, uint32_t timeout_ms = 20U) noexcept;

    std::size_t available() const noexcept;
    // 返回并清零自上次检查以来是否发生过丢包或硬件错误（供上层协议解析器复位半帧）
    bool consumeDiscontinuity() noexcept;

    void onRxEventInterrupt(uint16_t dma_position) noexcept;
    void onTxCompleteInterrupt() noexcept;
    void onErrorInterrupt(uint32_t hal_error) noexcept;
    void onTxAbortCompleteInterrupt() noexcept;

    UART_HandleTypeDef& handle() noexcept { return handle_; }
    UartPortStats stats() const noexcept;

private:
    bool startReception() noexcept;
    void recoverRxIfNeeded() noexcept;
    void pushRxRangeFromIsr(uint16_t begin, uint16_t end) noexcept;
    void notifyTxFromIsr(bool ok) noexcept;

    UART_HandleTypeDef& handle_;
    UartDmaStorage& dma_storage_;
    UartPortConfig config_;

    std::array<uint8_t, rx_ring_capacity> rx_pool_{};
    RingBuf_t rx_ring_{};

    StaticSemaphore_t rx_sem_buf_{};
    StaticSemaphore_t tx_mutex_buf_{};
    StaticSemaphore_t tx_sem_buf_{};
    SemaphoreHandle_t rx_sem_{nullptr};
    SemaphoreHandle_t tx_mutex_{nullptr};
    SemaphoreHandle_t tx_sem_{nullptr};

    uint16_t last_dma_position_{0U};
    std::atomic<bool> rx_restart_requested_{false};
    std::atomic<bool> rx_discontinuity_{false};
    std::atomic<bool> tx_ok_{false};
    bool started_{false};

    std::atomic<uint32_t> rx_bytes_{0U};
    std::atomic<uint32_t> rx_dropped_bytes_{0U};
    std::atomic<uint32_t> tx_bytes_{0U};
    std::atomic<uint32_t> framing_errors_{0U};
    std::atomic<uint32_t> noise_errors_{0U};
    std::atomic<uint32_t> overrun_errors_{0U};
    std::atomic<uint32_t> dma_errors_{0U};
};

} // namespace bsp
