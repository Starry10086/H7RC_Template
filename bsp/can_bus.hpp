#pragma once

#include "components/containers/ringbuf.h"
#include "fdcan.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace bsp {

struct CanFrame {
    uint32_t id{0U};
    bool extended{false};
    uint8_t length{8U};
    std::array<uint8_t, 8> data{};
    uint32_t timestamp_ms{0U};
};

struct CanBusStats {
    uint32_t received_frames{0U};
    uint32_t dropped_frames{0U};
    uint32_t invalid_frames{0U};
    uint32_t hal_errors{0U};
    uint32_t transmitted_frames{0U};
    uint32_t rejected_frames{0U};
    uint32_t unhandled_frames{0U};
};

class CanBus final {
public:
    using RxCallback = void (*)(void* ctx, const CanFrame& frame) noexcept;

    static constexpr std::size_t rx_queue_capacity = 64U;
    static constexpr std::size_t max_subscribers = 16U;

    explicit CanBus(FDCAN_HandleTypeDef& handle) noexcept;

    CanBus(const CanBus&) = delete;
    CanBus& operator=(const CanBus&) = delete;

    bool start() noexcept;
    bool send(const CanFrame& frame) noexcept;
    bool send(uint32_t id, bool extended, const uint8_t* data, uint8_t length = 8U) noexcept;

    // 通用函数指针订阅（支持精确 ID 与掩码匹配）
    bool subscribe(uint32_t id,
                   uint32_t mask,
                   bool extended,
                   RxCallback cb,
                   void* ctx = nullptr) noexcept;

    // 绑定对象成员函数模板：零虚函数、零动态内存
    template<auto MemberFn, typename T>
    bool subscribe(uint32_t id,
                   T& obj,
                   bool extended = false,
                   uint32_t mask = 0xFFFFFFFFU) noexcept {
        const uint32_t valid_bits = extended ? 0x1FFFFFFFU : 0x7FFU;
        return subscribe(
            id,
            mask & valid_bits,
            extended,
            [](void* ctx, const CanFrame& frame) noexcept {
                (static_cast<T*>(ctx)->*MemberFn)(frame);
            },
            &obj);
    }

    // 从接收环批量取出帧并按回调表分发
    void pollRx(std::size_t max_frames = 32U) noexcept;
    bool popReceived(CanFrame& frame) noexcept;

    void onRxFifo0Interrupt() noexcept;

    CanBusStats stats() const noexcept;
    FDCAN_HandleTypeDef& handle() noexcept { return handle_; }

private:
    struct Subscriber {
        uint32_t id{0U};
        uint32_t mask{0U};
        bool extended{false};
        void* ctx{nullptr};
        RxCallback cb{nullptr};
    };

    FDCAN_HandleTypeDef& handle_;
    std::array<uint8_t, rx_queue_capacity * sizeof(CanFrame) > rx_pool_{};
    RingBuf_t rx_ring_{};

    std::array<Subscriber, max_subscribers> subs_{};
    std::size_t sub_count_{0U};

    std::atomic<uint32_t> received_frames_{0U};
    std::atomic<uint32_t> dropped_frames_{0U};
    std::atomic<uint32_t> invalid_frames_{0U};
    std::atomic<uint32_t> hal_errors_{0U};
    std::atomic<uint32_t> transmitted_frames_{0U};
    std::atomic<uint32_t> rejected_frames_{0U};
    uint32_t unhandled_frames_{0U};
    bool started_{false};
};

} // namespace bsp
