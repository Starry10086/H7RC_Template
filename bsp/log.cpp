#include "bsp/log.hpp"
#include "bsp/timebase.hpp"

#include "FreeRTOS.h"
#include "SEGGER_RTT.h"
#include "semphr.h"
#include "stm32h7xx.h"
#include "task.h"

#include <cstdarg>
#include <cstdio>

namespace bsp::log {

namespace {

constexpr unsigned kTerminalUpBuffer = 0U;
constexpr std::size_t kLineCapacity = 256U;

StaticSemaphore_t log_mutex_buf{};
SemaphoreHandle_t log_mutex{nullptr};

bool inIsrContext() noexcept {
    return (SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk) != 0U;
}

const char* levelName(Level level) noexcept {
    switch (level) {
    case Level::Info:  return "INFO";
    case Level::Warn:  return "WARN";
    case Level::Error: return "ERROR";
    }
    return "UNK";
}

} // namespace

void init() noexcept {
    SEGGER_RTT_Init();
    (void)SEGGER_RTT_SetFlagsUpBuffer(kTerminalUpBuffer, SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    if (log_mutex == nullptr) {
        log_mutex = xSemaphoreCreateMutexStatic(&log_mutex_buf);
    }
}

void write(Level level, const char* format, ...) noexcept {
    if (format == nullptr) {
        return;
    }

    char line[kLineCapacity]{};
    const int prefix_len = std::snprintf(
        line,
        kLineCapacity,
        "[%10lu] [%s] ",
        static_cast<unsigned long>(nowMs()),
        levelName(level));
    if (prefix_len < 0) {
        return;
    }

    std::size_t used = static_cast<std::size_t>(prefix_len);
    if (used >= kLineCapacity) {
        used = kLineCapacity - 1U;
    }

    std::va_list args;
    va_start(args, format);
    const std::size_t rem = kLineCapacity - used;
    const int msg_len = std::vsnprintf(line + used, rem, format, args);
    va_end(args);

    if (msg_len < 0) {
        return;
    }

    const auto msg_size = static_cast<std::size_t>(msg_len);
    used = (msg_size >= rem) ? (kLineCapacity - 1U) : (used + msg_size);

    if (used == 0U || line[used - 1U] != '\n') {
        if (used < kLineCapacity - 1U) {
            line[used++] = '\n';
        } else {
            line[kLineCapacity - 2U] = '\n';
        }
    }

    const bool can_lock = (log_mutex != nullptr) &&
                          !inIsrContext() &&
                          (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (can_lock) {
        if (xSemaphoreTake(log_mutex, pdMS_TO_TICKS(2U)) != pdTRUE) {
            return;
        }
    }

    (void)SEGGER_RTT_Write(kTerminalUpBuffer, line, static_cast<unsigned>(used));

    if (can_lock) {
        (void)xSemaphoreGive(log_mutex);
    }
}

bool shouldLog(ThrottleState& state, uint32_t period_ms) noexcept {
    const uint32_t now_ms = nowMs();
    if (!state.initialized || (now_ms - state.last_log_ms) >= period_ms) {
        state.last_log_ms = now_ms;
        state.initialized = true;
        return true;
    }
    return false;
}

} // namespace bsp::log
