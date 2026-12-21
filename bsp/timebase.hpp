#pragma once

#include "stm32h7xx_hal.h"
#include <cstdint>

namespace bsp {

inline uint32_t nowMs() noexcept {
    return HAL_GetTick();
}

} // namespace bsp
