#pragma once

#include "components/protocol/cobs_codec.hpp"
#include "components/protocol/frame_codec.hpp"
#include "components/protocol/protocol_limits.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace protocol{
    enum class StreamEncodeStatus : std::uint8_t{
        ok,
        invalid_argument,   // 空指针，或 payload 超出协议上限
        raw_error,          // 原始帧组装失败（长度/容量）
        cobs_error          // COBS 编码失败
    };

class StreamEncoder final{
public:
    /*
     @brief 把 message_id + payload 组装为 wire 帧：raw = id + payload + crc16(LE)，
            wire = COBS(raw) + 0x00。结果保存在内部缓冲区，由 wire()/wireSize() 取出。
     @return ok 表示编码成功，此时 wireSize() > 0
     */
    StreamEncodeStatus encodeFrame(std::uint8_t message_id,
                                   const std::uint8_t* payload,
                                   std::size_t payload_size) noexcept{
        wire_size_ = 0U;
        if(payload == nullptr && payload_size != 0U){
            return StreamEncodeStatus::invalid_argument;
        }
        if(payload_size > max_payload_size){
            return StreamEncodeStatus::invalid_argument;
        }

        // 第一步：raw 帧 = message_id + payload + crc16，CRC 覆盖 message_id + payload
        std::size_t raw_size = 0U;
        if(!FrameCodec::encodeRaw(message_id,
                                  payload,
                                  payload_size,
                                  raw_buffer_.data(),
                                  raw_buffer_.size(),
                                  raw_size)){
            return StreamEncodeStatus::raw_error;
        }

        // 第二步：COBS 编码，nanocobs 自带末尾 0x00，不要再手动追加
        if(!cobsEncodeFrame(raw_buffer_.data(),
                            raw_size,
                            wire_buffer_.data(),
                            wire_buffer_.size(),
                            wire_size_)){
            wire_size_ = 0U;
            return StreamEncodeStatus::cobs_error;
        }

        return StreamEncodeStatus::ok;
    }

    const std::uint8_t* wire() const noexcept{ return wire_buffer_.data(); }
    std::size_t wireSize() const noexcept{ return wire_size_; }

private:
    std::array<std::uint8_t, max_raw_frame_size> raw_buffer_{};   // 组装 id+payload+crc
    std::array<std::uint8_t, max_wire_frame_size> wire_buffer_{}; // COBS 结果，含末尾 0x00
    std::size_t wire_size_{0U};
};
}
