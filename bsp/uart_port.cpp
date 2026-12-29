#include "bsp/uart_port.hpp"
#include "stm32h7xx_hal_dma.h"
#include "stm32h7xx_hal_uart_ex.h"

namespace bsp {

UartPort::UartPort(UART_HandleTypeDef& handle,
                   UartDmaStorage& dma_storage,
                   UartPortConfig config) noexcept
    : handle_(handle)
    , dma_storage_(dma_storage)
    , config_(config) {
    RingBuf_Init(&rx_ring_, rx_pool_.data(), static_cast<uint32_t>(rx_pool_.size()));
}

bool UartPort::init() noexcept {
    if (started_) {
        return true;
    }

    if (config_.enable_rx) {
        if (handle_.hdmarx == nullptr ||
            handle_.hdmarx->Init.Mode != DMA_CIRCULAR ||
            !isDmaBuffer(dma_storage_.rx.data(), dma_storage_.rx.size())) {
            return false;
        }
        rx_sem_ = xSemaphoreCreateBinaryStatic(&rx_sem_buf_);
        if (rx_sem_ == nullptr) {
            return false;
        }
    }

    if (config_.enable_tx) {
        if (handle_.hdmatx == nullptr || handle_.hdmatx->Init.Mode != DMA_NORMAL) {
            return false;
        }
        tx_mutex_ = xSemaphoreCreateMutexStatic(&tx_mutex_buf_);
        tx_sem_ = xSemaphoreCreateBinaryStatic(&tx_sem_buf_);
        if (tx_mutex_ == nullptr || tx_sem_ == nullptr) {
            return false;
        }
    }

    RingBuf_Clear(&rx_ring_);
    last_dma_position_ = 0U;
    rx_restart_requested_.store(false, std::memory_order_relaxed);
    rx_discontinuity_.store(false, std::memory_order_relaxed);

    if (config_.enable_rx && !startReception()) {
        return false;
    }

    started_ = true;
    return true;
}

bool UartPort::startReception() noexcept {
    if (handle_.RxState != HAL_UART_STATE_READY) {
        return false;
    }

    last_dma_position_ = 0U;
    __HAL_UART_CLEAR_FLAG(
        &handle_,
        UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF | UART_CLEAR_IDLEF);
    __HAL_UART_SEND_REQ(&handle_, UART_RXDATA_FLUSH_REQUEST);

    return HAL_UARTEx_ReceiveToIdle_DMA(
               &handle_,
               dma_storage_.rx.data(),
               static_cast<uint16_t>(dma_storage_.rx.size())) == HAL_OK;
}

void UartPort::recoverRxIfNeeded() noexcept {
    if (config_.enable_rx &&
        rx_restart_requested_.exchange(false, std::memory_order_acq_rel)) {
        if (!startReception()) {
            rx_restart_requested_.store(true, std::memory_order_relaxed);
        }
    }
}

std::size_t UartPort::available() const noexcept {
    return RingBuf_Used(&rx_ring_);
}

bool UartPort::consumeDiscontinuity() noexcept {
    return rx_discontinuity_.exchange(false, std::memory_order_acq_rel);
}

std::size_t UartPort::read(uint8_t* destination, std::size_t capacity, uint32_t timeout_ms) noexcept {
    if (!started_ || !config_.enable_rx || destination == nullptr || capacity == 0U) {
        return 0U;
    }

    recoverRxIfNeeded();

    const uint32_t first = RingBuf_Read(&rx_ring_, destination, static_cast<uint32_t>(capacity));
    if (first > 0U || timeout_ms == 0U || rx_sem_ == nullptr) {
        return first;
    }

    const TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    TickType_t remaining_ticks = (ticks > 0U) ? ticks : 1U;

    TimeOut_t timeout_state{};
    vTaskSetTimeOutState(&timeout_state);

    for(;;){
        xSemaphoreTake(rx_sem_, remaining_ticks);
        recoverRxIfNeeded();
        const uint32_t received = RingBuf_Read(&rx_ring_, destination, static_cast<uint32_t>(capacity));
        if (received > 0U) {
            return received;
        }
        if (xTaskCheckForTimeOut(&timeout_state, &remaining_ticks) != pdFALSE) {
            return 0U;
        }
    }
}

bool UartPort::write(const uint8_t* data, uint16_t size, uint32_t timeout_ms) noexcept {
    if (!started_ || !config_.enable_tx || tx_mutex_ == nullptr || tx_sem_ == nullptr ||
        data == nullptr || size == 0U || timeout_ms == 0U || !isDmaBuffer(data, size)) {
        return false;
    }

    const TickType_t wait_ticks = pdMS_TO_TICKS(timeout_ms);
    const TickType_t effective_ticks = (wait_ticks > 0U) ? wait_ticks : 1U;

    if (xSemaphoreTake(tx_mutex_, effective_ticks) != pdTRUE) {
        return false;
    }

    xSemaphoreTake(tx_sem_, 0U);
    tx_ok_.store(false, std::memory_order_relaxed);

    bool ok = false;
    if (HAL_UART_Transmit_DMA(&handle_, const_cast<uint8_t*>(data), size) == HAL_OK) {
        if (xSemaphoreTake(tx_sem_, effective_ticks) == pdTRUE) {
            ok = tx_ok_.load(std::memory_order_acquire);
            if (ok) {
                tx_bytes_.fetch_add(size, std::memory_order_relaxed);
            }
        } else {
            if (HAL_UART_AbortTransmit_IT(&handle_) == HAL_OK) {
                xSemaphoreTake(tx_sem_, pdMS_TO_TICKS(5U));
            }
        }
    }

    xSemaphoreGive(tx_mutex_);
    return ok;
}

void UartPort::onRxEventInterrupt(uint16_t dma_position) noexcept {
    if (dma_position > static_cast<uint16_t>(rx_dma_capacity)) {
        dma_errors_.fetch_add(1U, std::memory_order_relaxed);
        rx_discontinuity_.store(true, std::memory_order_release);
        return;
    }

    if (rx_restart_requested_.load(std::memory_order_acquire)) {
        return;
    }

    const HAL_UART_RxEventTypeTypeDef event_type = HAL_UARTEx_GetRxEventType(&handle_);
    const uint16_t previous = last_dma_position_;

    // 过滤 Circular DMA 刚启动时可能产生的空 IDLE (Size=capacity, previous=0)
    if (event_type == HAL_UART_RXEVENT_IDLE &&
        dma_position == static_cast<uint16_t>(rx_dma_capacity) &&
        previous == 0U) {
        return;
    }

    if (dma_position == previous) {
        return;
    }

    if (dma_position > previous) {
        pushRxRangeFromIsr(previous, dma_position);
    } else {
        pushRxRangeFromIsr(previous, static_cast<uint16_t>(rx_dma_capacity));
        if (dma_position != 0U) {
            pushRxRangeFromIsr(0U, dma_position);
        }
    }

    last_dma_position_ = dma_position;

    if (rx_sem_ != nullptr) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(rx_sem_, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void UartPort::pushRxRangeFromIsr(uint16_t begin, uint16_t end) noexcept {
    if (begin == end) {
        return;
    }

    const uint32_t count = static_cast<uint32_t>(end - begin);
    const uint32_t accepted = RingBuf_Put(&rx_ring_, dma_storage_.rx.data() + begin, count);
    rx_bytes_.fetch_add(accepted, std::memory_order_relaxed);
    if (accepted < count) {
        rx_dropped_bytes_.fetch_add(count - accepted, std::memory_order_relaxed);
        rx_discontinuity_.store(true, std::memory_order_release);
    }
}

void UartPort::notifyTxFromIsr(bool ok) noexcept {
    tx_ok_.store(ok, std::memory_order_release);
    if (tx_sem_ != nullptr) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(tx_sem_, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void UartPort::onTxCompleteInterrupt() noexcept {
    notifyTxFromIsr(true);
}

void UartPort::onTxAbortCompleteInterrupt() noexcept {
    notifyTxFromIsr(false);
}

void UartPort::onErrorInterrupt(uint32_t hal_error) noexcept {
    if ((hal_error & HAL_UART_ERROR_FE) != 0U) {
        framing_errors_.fetch_add(1U, std::memory_order_relaxed);
    }
    if ((hal_error & HAL_UART_ERROR_NE) != 0U) {
        noise_errors_.fetch_add(1U, std::memory_order_relaxed);
    }
    if ((hal_error & HAL_UART_ERROR_ORE) != 0U) {
        overrun_errors_.fetch_add(1U, std::memory_order_relaxed);
    }
    if ((hal_error & HAL_UART_ERROR_DMA) != 0U) {
        dma_errors_.fetch_add(1U, std::memory_order_relaxed);
    }

    constexpr uint32_t rx_error_mask =
        HAL_UART_ERROR_PE | HAL_UART_ERROR_FE | HAL_UART_ERROR_NE |
        HAL_UART_ERROR_ORE | HAL_UART_ERROR_DMA | HAL_UART_ERROR_RTO;

    if (config_.enable_rx && (hal_error & rx_error_mask) != 0U) {
        rx_discontinuity_.store(true, std::memory_order_release);
        rx_restart_requested_.store(true, std::memory_order_release);
        if (rx_sem_ != nullptr) {
            BaseType_t woken = pdFALSE;
            xSemaphoreGiveFromISR(rx_sem_, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
}

UartPortStats UartPort::stats() const noexcept {
    return UartPortStats{
        .rx_bytes = rx_bytes_.load(std::memory_order_relaxed),
        .rx_dropped_bytes = rx_dropped_bytes_.load(std::memory_order_relaxed),
        .tx_bytes = tx_bytes_.load(std::memory_order_relaxed),
        .framing_errors = framing_errors_.load(std::memory_order_relaxed),
        .noise_errors = noise_errors_.load(std::memory_order_relaxed),
        .overrun_errors = overrun_errors_.load(std::memory_order_relaxed),
        .dma_errors = dma_errors_.load(std::memory_order_relaxed),
    };
}

} // namespace bsp
