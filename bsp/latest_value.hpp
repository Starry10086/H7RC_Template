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
    // 高优先级任务抢占写入新数据时，timestamp_ms 可能比调用方缓存的 now_ms 领先 1~数 ms
    const auto age_ms = static_cast<std::int32_t>(now_ms - timestamp_ms);
    return (age_ms <= static_cast<std::int32_t>(timeout_ms)) && (age_ms >= -1000);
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
