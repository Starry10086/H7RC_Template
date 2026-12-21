#pragma once

#include "bsp/dma_buffer.hpp"
#include "FreeRTOS.h"
#include "semphr.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_i2c.h"

#include <atomic>
#include <cstdint>

namespace bsp {

enum class I2cMemAddrSize : uint8_t {
    Bits8,
    Bits16,
};

struct I2cBusStats {
    uint32_t completed{0U};
    uint32_t failed{0U};
    uint32_t timed_out{0U};
};

class I2cBus final {
public:
    explicit I2cBus(I2C_HandleTypeDef& handle) noexcept;

    I2cBus(const I2cBus&) = delete;
    I2cBus& operator=(const I2cBus&) = delete;

    bool init() noexcept;

    bool masterWrite(uint8_t addr_7bit, const uint8_t* tx, uint16_t size, uint32_t timeout_ms = 10U) noexcept;
    bool masterRead(uint8_t addr_7bit, uint8_t* rx, uint16_t size, uint32_t timeout_ms = 10U) noexcept;
    bool memWrite(uint8_t addr_7bit, uint16_t mem_addr, I2cMemAddrSize addr_size,
                  const uint8_t* tx, uint16_t size, uint32_t timeout_ms = 10U) noexcept;
    bool memRead(uint8_t addr_7bit, uint16_t mem_addr, I2cMemAddrSize addr_size,
                 uint8_t* rx, uint16_t size, uint32_t timeout_ms = 10U) noexcept;

    void onTransferCompleteInterrupt() noexcept;
    void onErrorInterrupt() noexcept;
    void onAbortCompleteInterrupt() noexcept;

    I2C_HandleTypeDef& handle() noexcept { return handle_; }
    I2cBusStats stats() const noexcept { return stats_; }

private:
    enum class Op : uint8_t {
        MasterWrite,
        MasterRead,
        MemWrite,
        MemRead,
    };

    bool execute(Op op, uint8_t addr_7bit, uint16_t mem_addr, I2cMemAddrSize addr_size,
                 uint8_t* buf, uint16_t size, uint32_t timeout_ms) noexcept;
    void notifyFromIsr(bool ok) noexcept;

    I2C_HandleTypeDef& handle_;
    StaticSemaphore_t mutex_buf_{};
    StaticSemaphore_t done_sem_buf_{};
    SemaphoreHandle_t mutex_{nullptr};
    SemaphoreHandle_t done_sem_{nullptr};

    std::atomic<bool> transfer_ok_{false};
    I2cBusStats stats_{};
};

class I2cDevice final {
public:
    I2cDevice(I2cBus& bus, uint8_t addr_7bit) noexcept
        : bus_(bus)
        , addr_(addr_7bit) {}

    uint8_t address() const noexcept { return addr_; }

    bool write(const uint8_t* tx, uint16_t size, uint32_t timeout_ms = 10U) noexcept {
        return bus_.masterWrite(addr_, tx, size, timeout_ms);
    }
    bool read(uint8_t* rx, uint16_t size, uint32_t timeout_ms = 10U) noexcept {
        return bus_.masterRead(addr_, rx, size, timeout_ms);
    }
    bool memWrite(uint16_t mem_addr, I2cMemAddrSize addr_size,
                  const uint8_t* tx, uint16_t size, uint32_t timeout_ms = 10U) noexcept {
        return bus_.memWrite(addr_, mem_addr, addr_size, tx, size, timeout_ms);
    }
    bool memRead(uint16_t mem_addr, I2cMemAddrSize addr_size,
                 uint8_t* rx, uint16_t size, uint32_t timeout_ms = 10U) noexcept {
        return bus_.memRead(addr_, mem_addr, addr_size, rx, size, timeout_ms);
    }

private:
    I2cBus& bus_;
    uint8_t addr_{0U};
};

} // namespace bsp
