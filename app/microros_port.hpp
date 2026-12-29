#pragma once

#include "bsp/usb_cdc.hpp"
#include <cstddef>

namespace app::microros_port {

struct AllocatorStats {
    std::size_t current_bytes{0U}; // micro-ROS 当前占用的净字节数（断线销毁后应回到 0）
    std::size_t peak_bytes{0U};    // 历史峰值占用字节数
    std::size_t failed_count{0U};  // 内存申请失败次数（非 0 说明 FreeRTOS 堆不够）
};

// 注册 FreeRTOS 内存分配器与基于 UsbCdc 的 micro-ROS Custom Transport
// 只需在 LinkTask 启动 micro-ROS 前调用一次
bool init(bsp::UsbCdc& usb) noexcept;

// 查询分配器内存水位，可在 diagnosticTask 中周期打印用于排查内存泄漏
AllocatorStats allocatorStats() noexcept;

} // namespace app::microros_port