#pragma once

#include <cstdint>

namespace messaging{
    template<typename T>
    struct Sample{
        T value{};
        std::uint32_t timestamp_ms{0U};
        std::uint32_t sequence{0U};
    };

    constexpr bool sampleFresh(std::uint32_t now_ms, std::uint32_t timestamp_ms, std::uint32_t timeout_ms) noexcept{
        return (now_ms - timestamp_ms) <= timeout_ms;
    }
}