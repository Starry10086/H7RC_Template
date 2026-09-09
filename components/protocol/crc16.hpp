#pragma once

#include <cstddef>
#include <cstdint>

namespace protocol {
    inline std::uint16_t crc16CcittFalse(const std::uint8_t* data, std::size_t size) noexcept{
        std::uint16_t crc = 0xFFFFU;
        
        for(std::size_t i = 0U; i < size; ++i){
            crc ^= static_cast<std::uint16_t>(data[i] << 8U);
            for(std::uint8_t bit = 0U; bit < 8U; ++bit){
                if((crc & 0x8000U) != 0U){
                    crc = static_cast<std::uint16_t>((crc << 1U) ^ 0x1021U);
                }
                else{
                    crc = static_cast<std::uint16_t>(crc << 1U);
                }
            }
        }
        return crc;
    }
}