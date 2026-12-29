#include "app/microros_port.hpp"

#if defined(APP_ENABLE_MICROROS)

#include <rcutils/allocator.h>
#include <rmw_microros/rmw_microros.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>

#include "FreeRTOS.h"
#include "task.h"
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <limits>
#include <sys/types.h>
#include <unistd.h>

namespace app::microros_port {

namespace {

// 预留 8 字节头部保存申请长度，既支持 realloc/统计，又保持 Cortex-M7 的 8 字节内存对齐
constexpr std::size_t kAllocHeaderBytes = 8U;
static_assert(kAllocHeaderBytes >= sizeof(std::size_t), "Header must fit size_t");

constexpr uint32_t kUsbWriteTimeoutMs = 100U;

std::atomic<std::size_t> g_current_bytes{0U};
std::atomic<std::size_t> g_peak_bytes{0U};
std::atomic<std::size_t> g_failed_count{0U};

void recordAlloc(std::size_t bytes) noexcept {
    const std::size_t cur = g_current_bytes.fetch_add(bytes, std::memory_order_relaxed) + bytes;
    std::size_t peak = g_peak_bytes.load(std::memory_order_relaxed);
    while (cur > peak && !g_peak_bytes.compare_exchange_weak(peak, cur, std::memory_order_relaxed)) 
    {}
}

void recordFree(std::size_t bytes) noexcept {
    g_current_bytes.fetch_sub(bytes, std::memory_order_relaxed);
}

// ==================== FreeRTOS 内存分配器 ====================

void* freertosAllocate(std::size_t size, void* state) {
    (void)state;
    // size == 0 时也分配 1 字节，避免返回 nullptr 被 rcutils 误判为 OOM
    const std::size_t payload = (size == 0U) ? 1U : size;
    if (payload > (std::numeric_limits<std::size_t>::max() - kAllocHeaderBytes)) {
        g_failed_count.fetch_add(1U, std::memory_order_relaxed);
        return nullptr;
    }

    void* raw = pvPortMalloc(kAllocHeaderBytes + payload);
    if (raw == nullptr) {
        g_failed_count.fetch_add(1U, std::memory_order_relaxed);
        return nullptr;
    }

    std::memcpy(raw, &size, sizeof(size));
    recordAlloc(size);
    return static_cast<uint8_t*>(raw) + kAllocHeaderBytes;
}

void freertosDeallocate(void* pointer, void* state) {
    (void)state;
    if (pointer == nullptr) {
        return;
    }

    uint8_t* raw = static_cast<uint8_t*>(pointer) - kAllocHeaderBytes;
    std::size_t old_size = 0U;
    std::memcpy(&old_size, raw, sizeof(old_size));
    recordFree(old_size);
    vPortFree(raw);
}

void* freertosReallocate(void* pointer, std::size_t size, void* state) {
    if (pointer == nullptr) {
        return freertosAllocate(size, state);
    }
    if (size == 0U) {
        freertosDeallocate(pointer, state);
        return nullptr;
    }

    std::size_t old_size = 0U;
    std::memcpy(&old_size, static_cast<uint8_t*>(pointer) - kAllocHeaderBytes, sizeof(old_size));

    void* new_ptr = freertosAllocate(size, state);
    if (new_ptr == nullptr) {
        // 标准 realloc 语义：扩容失败时不得释放旧指针
        return nullptr;
    }

    const std::size_t copy_bytes = std::min(old_size, size);
    if (copy_bytes > 0U) {
        std::memcpy(new_ptr, pointer, copy_bytes);
    }
    freertosDeallocate(pointer, state);
    return new_ptr;
}

void* freertosZeroAllocate(std::size_t count, std::size_t size, void* state) {
    if (count != 0U &&
        size > (std::numeric_limits<std::size_t>::max() - kAllocHeaderBytes) / count) {
        g_failed_count.fetch_add(1U, std::memory_order_relaxed);
        return nullptr;
    }

    const std::size_t total = count * size;
    void* ptr = freertosAllocate(total, state);
    if (ptr != nullptr && total > 0U) {
        std::memset(ptr, 0, total);
    }
    return ptr;
}

// ==================== USB CDC Custom Transport ====================

bool usbTransportOpen(struct uxrCustomTransport* transport) {
    if (transport == nullptr || transport->args == nullptr) {
        return false;
    }
    auto* usb = static_cast<bsp::UsbCdc*>(transport->args);
    if (!usb->hostReady()) {
        return false;
    }
    usb->clearRx(); // 清掉上次断线残留的半包数据
    return true;
}

bool usbTransportClose(struct uxrCustomTransport* transport) {
    if (transport == nullptr || transport->args == nullptr) {
        return false;
    }
    auto* usb = static_cast<bsp::UsbCdc*>(transport->args);
    usb->clearRx();
    return true;
}

std::size_t usbTransportWrite(struct uxrCustomTransport* transport,
                              const uint8_t* buf,
                              std::size_t len,
                              uint8_t* err) {
    if (transport == nullptr || transport->args == nullptr || buf == nullptr || len == 0U) {
        if (err != nullptr) {
            *err = 1U;
        }
        return 0U;
    }

    auto* usb = static_cast<bsp::UsbCdc*>(transport->args);
    if (!usb->write(buf, len, kUsbWriteTimeoutMs)) {
        if (err != nullptr) {
            *err = 1U;
        }
        return 0U;
    }

    if (err != nullptr) {
        *err = 0U;
    }
    return len;
}

std::size_t usbTransportRead(struct uxrCustomTransport* transport,
                             uint8_t* buf,
                             std::size_t len,
                             int timeout,
                             uint8_t* err) {
    if (transport == nullptr || transport->args == nullptr || buf == nullptr || len == 0U) {
        if (err != nullptr) {
            *err = 1U;
        }
        return 0U;
    }

    auto* usb = static_cast<bsp::UsbCdc*>(transport->args);
    const uint32_t wait_ms = (timeout > 0) ? static_cast<uint32_t>(timeout) : 0U;
    const std::size_t n = usb->read(buf, len, wait_ms);

    if (err != nullptr) {
        // 没读到数据时：主机仍在线视为正常超时(0)，主机已断开才报传输错误(1)
        *err = (n == 0U && !usb->hostReady()) ? 1U : 0U;
    }
    return n;
}

} // namespace

bool init(bsp::UsbCdc& usb) noexcept {
    rcutils_allocator_t allocator = rcutils_get_zero_initialized_allocator();
    allocator.allocate = &freertosAllocate;
    allocator.deallocate = &freertosDeallocate;
    allocator.reallocate = &freertosReallocate;
    allocator.zero_allocate = &freertosZeroAllocate;
    allocator.state = nullptr;

    if (!rcutils_set_default_allocator(&allocator)) {
        return false;
    }

    const rmw_ret_t ret = rmw_uros_set_custom_transport(
        true,   // framing = true: USB 字节流启用 HDLC 成帧
        &usb,   // 存入 transport->args，供 4 个 C 回调取出 UsbCdc 实例
        &usbTransportOpen,
        &usbTransportClose,
        &usbTransportWrite,
        &usbTransportRead);

    return ret == RMW_RET_OK;
}

AllocatorStats allocatorStats() noexcept {
    return AllocatorStats{
        .current_bytes = g_current_bytes.load(std::memory_order_relaxed),
        .peak_bytes = g_peak_bytes.load(std::memory_order_relaxed),
        .failed_count = g_failed_count.load(std::memory_order_relaxed),
    };
}

} // namespace app::microros_port

// ==================== POSIX 时钟与延时实现 ====================

extern "C" int clock_gettime(clockid_t clk_id, struct timespec* tp) {
    (void)clk_id;
    if (tp == nullptr) {
        return -1;
    }

    // 用 FreeRTOS 内核原生溢出计数 + 当前 tick，得到无回绕的 64 位毫秒时间戳
    TimeOut_t timeout_state{};
    vTaskSetTimeOutState(&timeout_state);

    const uint64_t ticks = (static_cast<uint64_t>(static_cast<uint32_t>(timeout_state.xOverflowCount)) << 32U) 
                           | static_cast<uint64_t>(timeout_state.xTimeOnEntering);
    const uint64_t total_ms = ticks * portTICK_PERIOD_MS;

    tp->tv_sec = static_cast<time_t>(total_ms / 1000ULL);  // 整秒
    tp->tv_nsec = static_cast<long>((total_ms % 1000ULL) * 1000000ULL); // 不足一秒的纳秒部分
    return 0;
}

extern "C" int usleep(useconds_t usec) {
    if (usec > 0U) {
        // 向上取整到毫秒并交出 CPU，避免忙等影响 1 kHz 控制任务
        const uint32_t ms = static_cast<uint32_t>((static_cast<uint64_t>(usec) + 999ULL) / 1000ULL);
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
    return 0;
}

#else

namespace app::microros_port {

bool init(bsp::UsbCdc&) noexcept {
    return false;
}

AllocatorStats allocatorStats() noexcept {
    return AllocatorStats{};
}

} // namespace app::microros_port

#endif