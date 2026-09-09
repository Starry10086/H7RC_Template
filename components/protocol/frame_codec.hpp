#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "protocol_limits.hpp"
#include "crc16.hpp"

namespace{
    inline void writeU16Le(std::uint8_t* destination, std::uint16_t value) noexcept{
        destination[0] = static_cast<std::uint8_t>(value & 0xFFU);
        destination[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    }
    inline std::uint16_t readU16Le(const std::uint8_t* source) noexcept{
        return static_cast<std::uint16_t>(source[0]) | (static_cast<std::uint16_t>(source[1]) << 8U);
    }
}

namespace protocol{
    enum class FrameDecodeStatus : std::uint8_t{
        ok,
        invalid_argument,
        invalid_length,
        crc_mismatch
    };
    struct FrameView{
        std::uint8_t message_id{0U};
        const std::uint8_t* payload{nullptr};
        std::size_t payload_size{0U};
    };

class FrameCodec final{
public:
    static bool encodeRaw(std::uint8_t message_id,
                          const std::uint8_t* payload,
                          std::size_t payload_size,
                          std::uint8_t* raw,
                          std::size_t raw_capacity,
                          std::size_t& raw_size) noexcept{
        raw_size = 0U;
        if (raw == nullptr ||
            (payload == nullptr && payload_size != 0U)) {
            return false;
        }

        if (payload_size > max_payload_size) {
            return false;
        }

        const std::size_t crc_input_size = message_id_size + payload_size;
        const std::size_t required_size = crc_input_size + crc_size;
        if(required_size > raw_capacity){
            return false;
        }

        raw[0] = message_id;
        if(payload_size != 0U){
            std::memcpy(raw + message_id_size, payload, payload_size);
        }

        const std::uint16_t crc = crc16CcittFalse(raw, crc_input_size);
        writeU16Le(raw + crc_input_size, crc);
        raw_size = required_size;
        return true;
    }
    static FrameDecodeStatus decodeRaw(const std::uint8_t* raw,
                                       std::size_t raw_size,
                                       FrameView& frame) noexcept{
        frame = {};
        if (raw == nullptr) {
            return FrameDecodeStatus::invalid_argument;
        }

        if (raw_size < message_id_size + crc_size ||
            raw_size > max_raw_frame_size) {
            return FrameDecodeStatus::invalid_length;
        }

        const std::size_t crc_offset = raw_size - crc_size;
        const std::uint16_t received_crc = readU16Le(raw + crc_offset);
        const std::uint16_t calculated_crc = crc16CcittFalse(raw, crc_offset);
        if(received_crc != calculated_crc){
            return FrameDecodeStatus::crc_mismatch;
        }

        frame.message_id = raw[0];
        frame.payload = raw + message_id_size;
        frame.payload_size = raw_size - message_id_size - crc_size;
        return FrameDecodeStatus::ok;
    }
};
}