#pragma once

#include "FreeRTOS.h"
#include "queue.h"

#include <array>
#include <cstdint>
#include <type_traits>

namespace messaging {

template<typename T>
class LatestValue final{
    static_assert(std::is_trivially_copyable_v<T>);
public:
    LatestValue() = default;
    LatestValue(const LatestValue&) = delete;
    LatestValue& operator=(const LatestValue&) = delete;

    bool init() noexcept{
        if(handle_ != nullptr)
            return true;
    
        handle_ = xQueueCreateStatic(1U, sizeof(T), storage_.data(), &control_block_);
        return handle_ != nullptr;
    }

    bool publish(const T& value) noexcept{
        if(handle_ == nullptr)
            return false;
        return xQueueOverwrite(handle_, &value) == pdTRUE;
    }

    bool read(T& value) noexcept{
        if(handle_ == nullptr)
            return false;
        return xQueuePeek(handle_, &value, 0U) == pdTRUE;
    }
private:
    StaticQueue_t control_block_{};
    alignas(portBYTE_ALIGNMENT)
    std::array<std::uint8_t, sizeof(T)> storage_{};
    QueueHandle_t handle_{nullptr};
};
}