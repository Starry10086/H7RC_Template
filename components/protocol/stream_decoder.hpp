#pragma once

#include "cobs.h"
#include "components/protocol/frame_codec.hpp"
#include "components/protocol/protocol_limits.hpp"
#include "components/protocol/cobs_codec.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace protocol{
    enum class StreamDecodeStatus : std::uint8_t{
        no_frame,
        frame_ready,
        empty_delimiter,
        frame_too_long,
        cobs_error,
        invalid_frame,
        crc_mismatch
    };
class StreamDecoder final{
public:
    StreamDecodeStatus pushByte(std::uint8_t byte, FrameView& frame) noexcept{
        frame = {};
        if(dropping_frame_){
            if(byte == COBS_FRAME_DELIMITER){
                dropping_frame_ = false;
                wire_size_ = 0U;
            }
            return StreamDecodeStatus::no_frame;
        }

        if(byte != COBS_FRAME_DELIMITER){
            // 必须为帧末尾的0x00保留一个字节
            if(wire_size_ >= wire_buffer_.size() - 1U){
                dropping_frame_ = true;
                wire_size_ = 0U;
                return StreamDecodeStatus::frame_too_long;
            }
            wire_buffer_[wire_size_++] = byte;
            return StreamDecodeStatus::no_frame;
        }

        if(wire_size_ == 0U){
            return StreamDecodeStatus::empty_delimiter;
        }

        wire_buffer_[wire_size_++] = byte;
        std::size_t raw_size = 0U;
        const bool cobs_ok = cobsDecodeFrame(wire_buffer_.data(),
                                             wire_size_,
                                             raw_buffer_.data(),
                                             raw_buffer_.size(),
                                             raw_size);
        wire_size_ = 0U;
        if(!cobs_ok){
            return StreamDecodeStatus::cobs_error;
        }

        const FrameDecodeStatus frame_status = FrameCodec::decodeRaw(raw_buffer_.data(),
                                                                     raw_size,
                                                                     frame);
        switch(frame_status){
            case FrameDecodeStatus::ok:
                return StreamDecodeStatus::frame_ready;
            case FrameDecodeStatus::crc_mismatch:
                return StreamDecodeStatus::crc_mismatch;
            case FrameDecodeStatus::invalid_argument:
            case FrameDecodeStatus::invalid_length:
                return StreamDecodeStatus::invalid_frame;
        }
        return StreamDecodeStatus::invalid_frame;
    }

    void reset() noexcept{
        wire_size_ = 0U;
        dropping_frame_ = false;
    }

private:
    std::array<std::uint8_t, max_wire_frame_size> wire_buffer_{};   //保存USB线上收到的COBS帧
    std::array<std::uint8_t, max_raw_frame_size> raw_buffer_{};  //保存解码后的原始帧
    std::size_t wire_size_{0U};
    bool dropping_frame_{false};
};
}