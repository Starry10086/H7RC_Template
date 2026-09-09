#pragma once

#include <cstddef>

namespace protocol{
    inline constexpr std::size_t message_id_size = 1U;
    inline constexpr std::size_t crc_size = 2U;

    inline constexpr std::size_t max_raw_frame_size = 256U;
    inline constexpr std::size_t max_payload_size = max_raw_frame_size - message_id_size - crc_size;

    // 与 nanocobs 的 COBS_ENCODE_MAX() 保持一致，结果包含末尾 0x00。
    constexpr std::size_t cobsEncodeMax(std::size_t decoded_size) noexcept{
        return 1U + decoded_size + ((decoded_size + 253U) / 254U) + ((decoded_size == 0U) ? 1U : 0U);
    }

    inline constexpr std::size_t max_wire_frame_size = cobsEncodeMax(max_raw_frame_size);
}