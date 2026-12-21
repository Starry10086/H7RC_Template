#include "bsp/spi_bus.hpp"

namespace bsp {

SpiBus::SpiBus(SPI_HandleTypeDef& handle) noexcept
    : handle_(handle) {}

bool SpiBus::init() noexcept {
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutexStatic(&mutex_buf_);
    }
    if (done_sem_ == nullptr) {
        done_sem_ = xSemaphoreCreateBinaryStatic(&done_sem_buf_);
    }
    return mutex_ != nullptr && done_sem_ != nullptr;
}

bool SpiBus::transfer(SpiChipSelect cs,
                      const uint8_t* tx,
                      uint8_t* rx,
                      uint16_t size,
                      uint32_t timeout_ms) noexcept {
    if (mutex_ == nullptr || done_sem_ == nullptr ||
        tx == nullptr || rx == nullptr || size == 0U || timeout_ms == 0U ||
        !cs.valid() || !isDmaBuffer(tx, size) || !isDmaBuffer(rx, size)) {
        return false;
    }

    const TickType_t wait_ticks = pdMS_TO_TICKS(timeout_ms);
    const TickType_t effective_ticks = (wait_ticks > 0U) ? wait_ticks : 1U;

    if (xSemaphoreTake(mutex_, effective_ticks) != pdTRUE) {
        return false;
    }

    (void)xSemaphoreTake(done_sem_, 0U);
    transfer_ok_.store(false, std::memory_order_relaxed);
    active_cs_ = cs;
    active_cs_.setActive(true);

    const HAL_StatusTypeDef start_res = HAL_SPI_TransmitReceive_DMA(
        &handle_,
        const_cast<uint8_t*>(tx),
        rx,
        size);

    bool ok = false;
    if (start_res != HAL_OK) {
        active_cs_.setActive(false);
        active_cs_ = {};
        ++stats_.failed;
    } else if (xSemaphoreTake(done_sem_, effective_ticks) == pdTRUE) {
        active_cs_.setActive(false);
        active_cs_ = {};
        ok = transfer_ok_.load(std::memory_order_acquire);
        if (ok) {
            ++stats_.completed;
        } else {
            ++stats_.failed;
        }
    } else {
        active_cs_.setActive(false);
        if (HAL_SPI_Abort_IT(&handle_) == HAL_OK) {
            (void)xSemaphoreTake(done_sem_, pdMS_TO_TICKS(5U));
        }
        active_cs_ = {};
        ++stats_.timed_out;
    }

    (void)xSemaphoreGive(mutex_);
    return ok;
}

void SpiBus::notifyFromIsr(bool ok) noexcept {
    active_cs_.setActive(false);
    transfer_ok_.store(ok, std::memory_order_release);
    if (done_sem_ != nullptr) {
        BaseType_t woken = pdFALSE;
        (void)xSemaphoreGiveFromISR(done_sem_, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void SpiBus::onTxRxCompleteInterrupt() noexcept {
    notifyFromIsr(true);
}

void SpiBus::onErrorInterrupt() noexcept {
    notifyFromIsr(false);
}

void SpiBus::onAbortCompleteInterrupt() noexcept {
    notifyFromIsr(false);
}

} // namespace bsp
