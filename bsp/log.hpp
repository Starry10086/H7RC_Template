#pragma once

#include <cstdint>

namespace bsp::log {

enum class Level : uint8_t {
    Info,
    Warn,
    Error,
};

struct ThrottleState {
    uint32_t last_log_ms{0U};
    bool initialized{false};
};

void init() noexcept;
bool shouldLog(ThrottleState& state, uint32_t period_ms) noexcept;

#if defined(__GNUC__)
__attribute__((format(printf, 2, 3)))
#endif
void write(Level level, const char* format, ...) noexcept;

} // namespace bsp::log

#define LOG_INFO(...)  ::bsp::log::write(::bsp::log::Level::Info, __VA_ARGS__)
#define LOG_WARN(...)  ::bsp::log::write(::bsp::log::Level::Warn, __VA_ARGS__)
#define LOG_ERROR(...) ::bsp::log::write(::bsp::log::Level::Error, __VA_ARGS__)

#define LOG_INFO_THROTTLE(PERIOD_MS, ...)                                      \
    do {                                                                       \
        static ::bsp::log::ThrottleState throttle_state{};                     \
        if (::bsp::log::shouldLog(throttle_state,                              \
                                  static_cast<uint32_t>(PERIOD_MS))) {         \
            LOG_INFO(__VA_ARGS__);                                             \
        }                                                                      \
    } while (false)

#define LOG_WARN_THROTTLE(PERIOD_MS, ...)                                      \
    do {                                                                       \
        static ::bsp::log::ThrottleState throttle_state{};                     \
        if (::bsp::log::shouldLog(throttle_state,                              \
                                  static_cast<uint32_t>(PERIOD_MS))) {         \
            LOG_WARN(__VA_ARGS__);                                             \
        }                                                                      \
    } while (false)
