#include "bsp/usb_cdc.hpp"
#include "usbd_cdc_if.h"
#include "usbd_def.h"

#include <algorithm>
#include <cstring>

namespace bsp {

namespace {
// USB_OTG_HS 当前工作于内置全速 PHY，批量端点最大包长 64 字节
constexpr std::size_t kEndpointPacketSize = CDC_DATA_FS_MAX_PACKET_SIZE;
} // namespace

UsbCdc::UsbCdc() noexcept {
    RingBuf_Init(&rx_ring_, rx_pool_.data(), static_cast<uint32_t>(rx_pool_.size()));
}

bool UsbCdc::init() noexcept {
    if (rx_sem_ == nullptr) {
        rx_sem_ = xSemaphoreCreateBinaryStatic(&rx_sem_buf_);
    }
    if (tx_sem_ == nullptr) {
        tx_sem_ = xSemaphoreCreateBinaryStatic(&tx_sem_buf_);
    }
    if (tx_mutex_ == nullptr) {
        tx_mutex_ = xSemaphoreCreateMutexStatic(&tx_mutex_buf_);
    }
    return rx_sem_ != nullptr && tx_sem_ != nullptr && tx_mutex_ != nullptr;
}

bool UsbCdc::configured() const noexcept {
    return configured_.load(std::memory_order_acquire);
}

bool UsbCdc::hostReady() const noexcept {
    return configured() && host_ready_.load(std::memory_order_acquire);
}

void UsbCdc::clearRx() noexcept {
    RingBuf_Clear(&rx_ring_);
}

std::size_t UsbCdc::read(uint8_t* destination, std::size_t capacity, uint32_t timeout_ms) noexcept {
    if (destination == nullptr || capacity == 0U) {
        return 0U;
    }

    if (reset_pending_.exchange(false, std::memory_order_acq_rel)) {
        RingBuf_Clear(&rx_ring_);
    }

    const uint32_t first = RingBuf_Read(&rx_ring_, destination, static_cast<uint32_t>(capacity));
    if (first > 0U || timeout_ms == 0U || rx_sem_ == nullptr) {
        return first;
    }

    const TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    TickType_t remaining_ticks = (ticks > 0U) ? ticks : 1U;

    TimeOut_t timeout_state{};
    vTaskSetTimeOutState(&timeout_state);

    for (;;) {
        xSemaphoreTake(rx_sem_, remaining_ticks);

        if (reset_pending_.exchange(false, std::memory_order_acq_rel)){
            RingBuf_Clear(&rx_ring_);
            return 0U;
        }

        const uint32_t received = RingBuf_Read(&rx_ring_, destination, static_cast<uint32_t>(capacity));
        if (received > 0U) {
            return received;
        }

        if (xTaskCheckForTimeOut(&timeout_state, &remaining_ticks) != pdFALSE) {
            return 0U;
        }
    }
}

bool UsbCdc::transmitPacket(const uint8_t* buf, uint16_t len, TickType_t wait_ticks) noexcept {
    if (!hostReady()) {
        return false;
    }

    xSemaphoreTake(tx_sem_, 0U);
    if (CDC_Transmit_HS(const_cast<uint8_t*>(buf), len) != USBD_OK) {
        return false;
    }

    return xSemaphoreTake(tx_sem_, wait_ticks) == pdTRUE;
}

bool UsbCdc::write(const uint8_t* data, std::size_t size, uint32_t timeout_ms) noexcept {
    if (data == nullptr || size == 0U || timeout_ms == 0U ||
        tx_mutex_ == nullptr || tx_sem_ == nullptr || !hostReady()) {
        return false;
    }

    const TickType_t wait_ticks = pdMS_TO_TICKS(timeout_ms);
    const TickType_t effective_ticks = (wait_ticks > 0U) ? wait_ticks : 1U;

    if (xSemaphoreTake(tx_mutex_, effective_ticks) != pdTRUE) {
        return false;
    }

    bool ok = true;
    std::size_t offset = 0U;
    while (offset < size) {
        const std::size_t chunk = std::min(size - offset, tx_chunk_capacity);
        std::memcpy(tx_buf_.data(), data + offset, chunk);

        if (!transmitPacket(tx_buf_.data(), static_cast<uint16_t>(chunk), effective_ticks)) {
            ok = false;
            break;
        }
        offset += chunk;

        // 末尾包长度恰为 64B 整数倍时补发 ZLP，通知主机结束当前 bulk IN URB
        if (offset == size && (chunk % kEndpointPacketSize) == 0U) {
            if (!transmitPacket(tx_buf_.data(), 0U, effective_ticks)) {
                ok = false;
                break;
            }
        }
    }

    xSemaphoreGive(tx_mutex_);
    return ok;
}

void UsbCdc::onConfigFromIsr() noexcept {
    configured_.store(true, std::memory_order_release);
    host_ready_.store(false, std::memory_order_release);
}

void UsbCdc::onDeconfigFromIsr() noexcept {
    configured_.store(false, std::memory_order_release);
    host_ready_.store(false, std::memory_order_release);
    reset_pending_.store(true, std::memory_order_release);

    BaseType_t woken = pdFALSE;
    if (rx_sem_ != nullptr) {
        xSemaphoreGiveFromISR(rx_sem_, &woken);
    }
    if (tx_sem_ != nullptr) {
        xSemaphoreGiveFromISR(tx_sem_, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

void UsbCdc::onControlLineStateFromIsr(uint16_t state) noexcept {
    host_ready_.store((state & 0x0001U) != 0U, std::memory_order_release);
}

std::size_t UsbCdc::onReceiveFromIsr(const uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size == 0U) {
        return 0U;
    }

    const uint32_t accepted = RingBuf_Put(&rx_ring_, data, static_cast<uint32_t>(size));
    if (accepted > 0U && rx_sem_ != nullptr) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(rx_sem_, &woken);
        portYIELD_FROM_ISR(woken);
    }
    return accepted;
}

void UsbCdc::onTransmitCompleteFromIsr() noexcept {
    if (tx_sem_ != nullptr) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(tx_sem_, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

} // namespace bsp
