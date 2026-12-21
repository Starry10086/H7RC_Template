#pragma once

#include "FreeRTOS.h"
#include "task.h"

#include <cstdint>
#include <type_traits>

namespace bsp {

template<typename T>
struct Sample {
    T value{};
    std::uint32_t timestamp_ms{0U};
    std::uint32_t sequence{0U};
};

constexpr bool sampleFresh(std::uint32_t now_ms,
                           std::uint32_t timestamp_ms,
                           std::uint32_t timeout_ms) noexcept {
    return (now_ms - timestamp_ms) <= timeout_ms;
}

// 单核 Cortex-M7 跨任务最新值邮箱：使用极短临界区拷贝替代 FreeRTOS 单元素队列，
// 零队列控制块内存占用、免 init()、拷贝耗时亚微秒级。
template<typename T>
class LatestValue final {
    static_assert(std::is_trivially_copyable_v<T>);

public:
    LatestValue() = default;
    LatestValue(const LatestValue&) = delete;
    LatestValue& operator=(const LatestValue&) = delete;

    void publish(const T& value) noexcept {
        taskENTER_CRITICAL();
        value_ = value;
        valid_ = true;
        taskEXIT_CRITICAL();
    }

    bool read(T& out) const noexcept {
        taskENTER_CRITICAL();
        const bool ok = valid_;
        if (ok) {
            out = value_;
        }
        taskEXIT_CRITICAL();
        return ok;
    }

    void clear() noexcept {
        taskENTER_CRITICAL();
        valid_ = false;
        taskEXIT_CRITICAL();
    }

private:
    T value_{};
    bool valid_{false};
};

} // namespace bsp
