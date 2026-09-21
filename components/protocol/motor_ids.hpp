#pragma once

#include <cstddef>
#include <cstdint>

namespace protocol{
    // 上下位机共享的逻辑电机编号。
    // 已发布的编号不要修改；新增电机在末尾追加。
    // 当前编号保持连续，固件用它作为数组下标。
    enum class MotorSlot : std::uint8_t{
        left_front = 0U,
        right_front = 1U,
        right_back = 2U,
        left_back = 3U,
        dm4310 = 4U,
        rs01 = 5U,

        count = 6U
    };

    inline constexpr std::size_t motor_count = static_cast<std::size_t>(MotorSlot::count);
    constexpr bool isValidMotorSlot(std::uint8_t value){
        return value < static_cast<std::uint8_t>(MotorSlot::count);
    }
}