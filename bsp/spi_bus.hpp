#pragma once

#include "bsp/dma_buffer.hpp"
#include "FreeRTOS.h"
#include "semphr.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_gpio.h"
#include "stm32h7xx_hal_spi.h"

#include <atomic>
#include <cstdint>

namespace bsp {

struct SpiChipSelect {
    GPIO_TypeDef* port{nullptr};
    uint16_t pin{0U};
    bool active_low{true};

    bool valid() const noexcept {
        return port != nullptr && pin != 0U;
    }

    void setActive(bool active) const noexcept {
        if (!valid()) {
            return;
        }
        const GPIO_PinState pin_state =
            (active == active_low) ? GPIO_PIN_RESET : GPIO_PIN_SET;
        HAL_GPIO_WritePin(port, pin, pin_state);
    }
};

struct SpiBusStats {
    uint32_t completed{0U};
    uint32_t failed{0U};
    uint32_t timed_out{0U};
};

class SpiBus final {
public:
    explicit SpiBus(SPI_HandleTypeDef& handle) noexcept;

    SpiBus(const SpiBus&) = delete;
    SpiBus& operator=(const SpiBus&) = delete;

    bool init() noexcept;

    // 同步阻塞等待 DMA 完成（由互斥锁保护总线，信号量在 ISR 中唤醒）
    bool transfer(SpiChipSelect cs,
                  const uint8_t* tx,
                  uint8_t* rx,
                  uint16_t size,
                  uint32_t timeout_ms = 5U) noexcept;

    void onTxRxCompleteInterrupt() noexcept;
    void onErrorInterrupt() noexcept;
    void onAbortCompleteInterrupt() noexcept;

    SPI_HandleTypeDef& handle() noexcept { return handle_; }
    SpiBusStats stats() const noexcept { return stats_; }

private:
    void notifyFromIsr(bool ok) noexcept;

    SPI_HandleTypeDef& handle_;
    StaticSemaphore_t mutex_buf_{};
    StaticSemaphore_t done_sem_buf_{};
    SemaphoreHandle_t mutex_{nullptr};
    SemaphoreHandle_t done_sem_{nullptr};

    SpiChipSelect active_cs_{};
    std::atomic<bool> transfer_ok_{false};
    SpiBusStats stats_{};
};

class SpiDevice final {
public:
    SpiDevice(SpiBus& bus, SpiChipSelect cs) noexcept
        : bus_(bus)
        , cs_(cs) {}

    bool transfer(const uint8_t* tx, uint8_t* rx, uint16_t size, uint32_t timeout_ms = 5U) noexcept {
        return bus_.transfer(cs_, tx, rx, size, timeout_ms);
    }

    SpiChipSelect chipSelect() const noexcept { return cs_; }

private:
    SpiBus& bus_;
    SpiChipSelect cs_;
};

} // namespace bsp
