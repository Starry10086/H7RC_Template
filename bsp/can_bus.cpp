#include "bsp/can_bus.hpp"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_fdcan.h"

#include <cstring>

namespace bsp {

namespace {

constexpr std::array<uint32_t, 9> kHalDlcTable{
    FDCAN_DLC_BYTES_0,
    FDCAN_DLC_BYTES_1,
    FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3,
    FDCAN_DLC_BYTES_4,
    FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6,
    FDCAN_DLC_BYTES_7,
    FDCAN_DLC_BYTES_8,
};

bool decodeClassicDlc(uint32_t dlc, uint8_t& length) noexcept {
    for (uint8_t i = 0U; i < kHalDlcTable.size(); ++i) {
        if (kHalDlcTable[i] == dlc) {
            length = i;
            return true;
        }
    }
    length = 0U;
    return false;
}

} // namespace

CanBus::CanBus(FDCAN_HandleTypeDef& handle) noexcept
    : handle_(handle) {
    (void)RingBuf_Init(&rx_ring_, rx_pool_.data(), static_cast<uint32_t>(rx_pool_.size()));
}

bool CanBus::start() noexcept {
    if (started_) {
        return true;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(
            &handle_,
            FDCAN_ACCEPT_IN_RX_FIFO0,
            FDCAN_ACCEPT_IN_RX_FIFO0,
            FDCAN_REJECT_REMOTE,
            FDCAN_REJECT_REMOTE) != HAL_OK) {
        hal_errors_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    if (HAL_FDCAN_Start(&handle_) != HAL_OK) {
        hal_errors_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    if (HAL_FDCAN_ActivateNotification(&handle_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK) {
        hal_errors_.fetch_add(1U, std::memory_order_relaxed);
        (void)HAL_FDCAN_Stop(&handle_);
        return false;
    }

    started_ = true;
    return true;
}

bool CanBus::send(const CanFrame& frame) noexcept {
    return send(frame.id, frame.extended, frame.data.data(), frame.length);
}

bool CanBus::send(uint32_t id, bool extended, const uint8_t* data, uint8_t length) noexcept {
    const uint32_t max_id = extended ? 0x1FFFFFFFU : 0x7FFU;
    if (!started_ || length > 8U || id > max_id || (length > 0U && data == nullptr)) {
        rejected_frames_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    std::array<uint8_t, 8> payload{};
    if (length > 0U) {
        std::memcpy(payload.data(), data, length);
    }

    FDCAN_TxHeaderTypeDef header{};
    header.Identifier = id;
    header.IdType = extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = kHalDlcTable[length];
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&handle_, &header, payload.data()) != HAL_OK) {
        hal_errors_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    transmitted_frames_.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

bool CanBus::subscribe(uint32_t id,
                       uint32_t mask,
                       bool extended,
                       RxCallback cb,
                       void* ctx) noexcept {
    const uint32_t valid_bits = extended ? 0x1FFFFFFFU : 0x7FFU;
    if (cb == nullptr || sub_count_ >= max_subscribers || mask == 0U ||
        (id & ~valid_bits) != 0U || (mask & ~valid_bits) != 0U) {
        return false;
    }

    const uint32_t masked_id = id & mask;
    for (std::size_t i = 0U; i < sub_count_; ++i) {
        const auto& s = subs_[i];
        if (s.extended == extended && (((s.id ^ masked_id) & (s.mask & mask)) == 0U)) {
            return false; // 防止重复或重叠路由
        }
    }

    subs_[sub_count_++] = Subscriber{
        .id = masked_id,
        .mask = mask,
        .extended = extended,
        .ctx = ctx,
        .cb = cb,
    };
    return true;
}

bool CanBus::popReceived(CanFrame& frame) noexcept {
    return RingBuf_ReadExact(
        &rx_ring_,
        reinterpret_cast<uint8_t*>(&frame),
        static_cast<uint32_t>(sizeof(CanFrame)));
}

void CanBus::pollRx(std::size_t max_frames) noexcept {
    CanFrame frame{};
    for (std::size_t count = 0U; count < max_frames && popReceived(frame); ++count) {
        bool handled = false;
        for (std::size_t i = 0U; i < sub_count_; ++i) {
            const auto& s = subs_[i];
            if (s.extended == frame.extended && (((frame.id ^ s.id) & s.mask) == 0U)) {
                s.cb(s.ctx, frame);
                handled = true;
                break;
            }
        }
        if (!handled) {
            ++unhandled_frames_;
        }
    }
}

void CanBus::onRxFifo0Interrupt() noexcept {
    while (HAL_FDCAN_GetRxFifoFillLevel(&handle_, FDCAN_RX_FIFO0) > 0U) {
        FDCAN_RxHeaderTypeDef header{};
        CanFrame frame{};

        if (HAL_FDCAN_GetRxMessage(&handle_, FDCAN_RX_FIFO0, &header, frame.data.data()) != HAL_OK) {
            hal_errors_.fetch_add(1U, std::memory_order_relaxed);
            break;
        }

        const bool valid_type = (header.IdType == FDCAN_STANDARD_ID) ||
                                (header.IdType == FDCAN_EXTENDED_ID);
        if (header.FDFormat != FDCAN_CLASSIC_CAN ||
            header.RxFrameType != FDCAN_DATA_FRAME ||
            !valid_type ||
            !decodeClassicDlc(header.DataLength, frame.length)) {
            invalid_frames_.fetch_add(1U, std::memory_order_relaxed);
            continue;
        }

        frame.id = header.Identifier;
        frame.extended = (header.IdType == FDCAN_EXTENDED_ID);
        frame.timestamp_ms = HAL_GetTick();

        if (!RingBuf_PutExact(
                &rx_ring_,
                reinterpret_cast<const uint8_t*>(&frame),
                static_cast<uint32_t>(sizeof(CanFrame)))) {
            dropped_frames_.fetch_add(1U, std::memory_order_relaxed);
            continue;
        }

        received_frames_.fetch_add(1U, std::memory_order_relaxed);
    }
}

CanBusStats CanBus::stats() const noexcept {
    return CanBusStats{
        .received_frames = received_frames_.load(std::memory_order_relaxed),
        .dropped_frames = dropped_frames_.load(std::memory_order_relaxed),
        .invalid_frames = invalid_frames_.load(std::memory_order_relaxed),
        .hal_errors = hal_errors_.load(std::memory_order_relaxed),
        .transmitted_frames = transmitted_frames_.load(std::memory_order_relaxed),
        .rejected_frames = rejected_frames_.load(std::memory_order_relaxed),
        .unhandled_frames = unhandled_frames_,
    };
}

} // namespace bsp
