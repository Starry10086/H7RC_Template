#pragma once

#include <cstddef>
#include <cstdint>

#include "cobs.h"

namespace protocol{
    /*
     @brief 对原始数据进行 COBS 编码，生成可传输的帧数据。
     @param raw 原始帧首地址
     @param raw_size 原始帧实际长度
     @param wire 输存放CBOS编码结果的缓冲区
     @param wire_capacity wire 缓冲区最多能装多少字节
     @param wire_size COBS 编码后的实际字节数
     @return 如果编码成功，返回 true；否则返回 false
     */
    inline bool cobsEncodeFrame(const std::uint8_t* raw, std::size_t raw_size,
                                std::uint8_t* wire, std::size_t wire_capacity, std::size_t& wire_size) noexcept{
        wire_size = 0U;
        if(raw == nullptr || wire == nullptr || raw_size == 0U){
            return false;
        }

        return cobs_encode(raw, raw_size, wire, wire_capacity, &wire_size) == COBS_RET_SUCCESS;
    }

    /*
     @brief 对 COBS 编码的帧数据进行解码，恢复原始数据。
     @param wire 收到完整 COBS 帧
     @param wire_size COBS 编码的帧实际长度，包括末尾的 0x00
     @param raw 存放解码结果的缓冲区
     @param raw_capacity raw 缓冲区最多能装多少字节
     @param raw_size 解码后的实际字节数
     @return 如果解码成功，返回 true；否则返回 false
     */
    inline bool cobsDecodeFrame(const std::uint8_t* wire, std::size_t wire_size,
                                std::uint8_t* raw, std::size_t raw_capacity, std::size_t& raw_size) noexcept{
        raw_size = 0U;
        if(wire == nullptr || raw == nullptr || wire_size < 2U){
            return false;
        }
        if(wire[wire_size - 1U] != COBS_FRAME_DELIMITER){
            return false;
        }

        return cobs_decode(wire, wire_size, raw, raw_capacity, &raw_size) == COBS_RET_SUCCESS;
    }
}