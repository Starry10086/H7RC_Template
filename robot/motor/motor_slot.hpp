#pragma once

#include "components/protocol/motor_ids.hpp"
#include <cstddef>

namespace robot::motor{
    using protocol::MotorSlot;
    using protocol::motor_count;

    // 底盘固定轮序：左前、右前、右后、左后。
    inline constexpr std::size_t chassis_wheel_count = 4U;

    constexpr std::size_t toIndex(MotorSlot slot) noexcept {
        return static_cast<std::size_t>(slot);
    }

} // namespace robot