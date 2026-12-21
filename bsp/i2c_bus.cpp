#include "bsp/i2c_bus.hpp"

namespace bsp {

I2cBus::I2cBus(I2C_HandleTypeDef& handle) noexcept
    : handle_(handle) {}

bool I2cBus::init() noexcept {
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutexStatic(&mutex_buf_);
    }
    if (done_sem_ == nullptr) {
        done_sem_ = xSemaphoreCreateBinaryStatic(&done_sem_buf_);
    }
    return mutex_ != nullptr && done_sem_ != nullptr;
}

bool I2cBus::masterWrite(uint8_t addr_7bit, const uint8_t* tx, uint16_t size, uint32_t timeout_ms) noexcept {
    return execute(Op::MasterWrite, addr_7bit, 0U, I2cMemAddrSize::Bits8,
                   const_cast<uint8_t*>(tx), size, timeout_ms);
}

bool I2cBus::masterRead(uint8_t addr_7bit, uint8_t* rx, uint16_t size, uint32_t timeout_ms) noexcept {
    return execute(Op::MasterRead, addr_7bit, 0U, I2cMemAddrSize::Bits8, rx, size, timeout_ms);
}

bool I2cBus::memWrite(uint8_t addr_7bit, uint16_t mem_addr, I2cMemAddrSize addr_size,
                      const uint8_t* tx, uint16_t size, uint32_t timeout_ms) noexcept {
    return execute(Op::MemWrite, addr_7bit, mem_addr, addr_size,
                   const_cast<uint8_t*>(tx), size, timeout_ms);
}

bool I2cBus::memRead(uint8_t addr_7bit, uint16_t mem_addr, I2cMemAddrSize addr_size,
                     uint8_t* rx, uint16_t size, uint32_t timeout_ms) noexcept {
    return execute(Op::MemRead, addr_7bit, mem_addr, addr_size, rx, size, timeout_ms);
}

bool I2cBus::execute(Op op, uint8_t addr_7bit, uint16_t mem_addr, I2cMemAddrSize addr_size,
                     uint8_t* buf, uint16_t size, uint32_t timeout_ms) noexcept {
    if (mutex_ == nullptr || done_sem_ == nullptr ||
        addr_7bit > 0x7FU || buf == nullptr || size == 0U || timeout_ms == 0U ||
        !isDmaBuffer(buf, size)) {
        return false;
    }

    const TickType_t wait_ticks = pdMS_TO_TICKS(timeout_ms);
    const TickType_t effective_ticks = (wait_ticks > 0U) ? wait_ticks : 1U;

    if (xSemaphoreTake(mutex_, effective_ticks) != pdTRUE) {
        return false;
    }

    (void)xSemaphoreTake(done_sem_, 0U);
    transfer_ok_.store(false, std::memory_order_relaxed);

    const uint16_t hal_addr = static_cast<uint16_t>(addr_7bit << 1U);
    const uint16_t hal_mem_size =
        (addr_size == I2cMemAddrSize::Bits8) ? I2C_MEMADD_SIZE_8BIT : I2C_MEMADD_SIZE_16BIT;

    HAL_StatusTypeDef start_res = HAL_ERROR;
    switch (op) {
    case Op::MasterWrite:
        start_res = HAL_I2C_Master_Transmit_DMA(&handle_, hal_addr, buf, size);
        break;
    case Op::MasterRead:
        start_res = HAL_I2C_Master_Receive_DMA(&handle_, hal_addr, buf, size);
        break;
    case Op::MemWrite:
        start_res = HAL_I2C_Mem_Write_DMA(&handle_, hal_addr, mem_addr, hal_mem_size, buf, size);
        break;
    case Op::MemRead:
        start_res = HAL_I2C_Mem_Read_DMA(&handle_, hal_addr, mem_addr, hal_mem_size, buf, size);
        break;
    }

    bool ok = false;
    if (start_res != HAL_OK) {
        ++stats_.failed;
    } else if (xSemaphoreTake(done_sem_, effective_ticks) == pdTRUE) {
        ok = transfer_ok_.load(std::memory_order_acquire);
        if (ok) {
            ++stats_.completed;
        } else {
            ++stats_.failed;
        }
    } else {
        if (HAL_I2C_Master_Abort_IT(&handle_, hal_addr) == HAL_OK) {
            (void)xSemaphoreTake(done_sem_, pdMS_TO_TICKS(5U));
        }
        ++stats_.timed_out;
    }

    (void)xSemaphoreGive(mutex_);
    return ok;
}

void I2cBus::notifyFromIsr(bool ok) noexcept {
    transfer_ok_.store(ok, std::memory_order_release);
    if (done_sem_ != nullptr) {
        BaseType_t woken = pdFALSE;
        (void)xSemaphoreGiveFromISR(done_sem_, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void I2cBus::onTransferCompleteInterrupt() noexcept {
    notifyFromIsr(true);
}

void I2cBus::onErrorInterrupt() noexcept {
    notifyFromIsr(false);
}

void I2cBus::onAbortCompleteInterrupt() noexcept {
    notifyFromIsr(false);
}

} // namespace bsp
