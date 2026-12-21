#pragma once

// 独立设备驱动：MTL1 激光测距传感器字节流解析器，仅依赖 C++20 标准库。

#include <array>
#include <cstddef>
#include <cstdint>

namespace device {

class MTL1 final {
public:
    struct Data {
        uint32_t distance_mm{0U};
        uint32_t timestamp_ms{0U};
        uint32_t sequence{0U};
        bool valid{false};
    };

    struct Stats {
        uint32_t rx_bytes{0U};
        uint32_t distance_frames{0U};
        uint32_t fault_frames{0U};
        uint32_t checksum_errors{0U};
        uint32_t unsupported_frames{0U};
        uint32_t parser_resets{0U};
    };

    MTL1() = default;
    MTL1(const MTL1&) = delete;
    MTL1& operator=(const MTL1&) = delete;

    // 喂入任意长度的串口接收字节流
    void feed(const uint8_t* bytes, std::size_t size, uint32_t now_ms = 0U) noexcept {
        if (bytes == nullptr || size == 0U) {
            return;
        }
        stats_.rx_bytes += static_cast<uint32_t>(size);
        for (std::size_t i = 0U; i < size; ++i) {
            consumeByte(bytes[i], now_ms);
        }
    }

    // 外部检测到串口硬件错误或环形缓冲丢包时调用，丢弃未收完的半帧
    void resetParser() noexcept {
        frame_length_ = 0U;
        ++stats_.parser_resets;
    }

    bool online(uint32_t now_ms, uint32_t offline_timeout_ms = 100U) const noexcept {
        return has_received_frame_ && ((now_ms - last_frame_ms_) <= offline_timeout_ms);
    }

    const Data& data() const noexcept { return data_; }
    const Stats& stats() const noexcept { return stats_; }
    uint32_t lastFrameTimeMs() const noexcept { return last_frame_ms_; }

private:
    static constexpr uint8_t header_0_ = 0xB4U;
    static constexpr uint8_t header_1_ = 0x69U;
    static constexpr std::size_t frame_size_ = 8U;

    static constexpr bool isDistanceFunction(uint8_t fn) noexcept {
        return fn == 0x02U || fn == 0x03U || fn == 0x04U;
    }

    static constexpr bool isFaultFunction(uint8_t fn) noexcept {
        return fn == 0x82U || fn == 0x83U || fn == 0x84U;
    }

    static uint8_t calculateBcc(const uint8_t* buf, std::size_t size) noexcept {
        uint8_t result = 0U;
        for (std::size_t i = 0U; i < size; ++i) {
            result ^= buf[i];
        }
        return result;
    }

    static uint32_t readUint32Be(const uint8_t* buf) noexcept {
        return (static_cast<uint32_t>(buf[0]) << 24U) |
               (static_cast<uint32_t>(buf[1]) << 16U) |
               (static_cast<uint32_t>(buf[2]) << 8U) |
               static_cast<uint32_t>(buf[3]);
    }

    void consumeByte(uint8_t byte, uint32_t now_ms) noexcept {
        if (frame_length_ == 0U) {
            if (byte == header_0_) {
                frame_[0] = byte;
                frame_length_ = 1U;
            }
            return;
        }

        if (frame_length_ == 1U) {
            if (byte == header_1_) {
                frame_[1] = byte;
                frame_length_ = 2U;
            } else if (byte != header_0_) {
                frame_length_ = 0U;
            }
            return;
        }

        frame_[frame_length_++] = byte;
        if (frame_length_ != frame_size_) {
            return;
        }

        if (calculateBcc(frame_.data(), frame_size_ - 1U) != frame_[frame_size_ - 1U]) {
            ++stats_.checksum_errors;
            recoverAfterInvalidFrame();
            return;
        }

        handleFrame(now_ms);
        frame_length_ = 0U;
    }

    void handleFrame(uint32_t now_ms) noexcept {
        const uint8_t fn = frame_[2];
        const uint32_t value = readUint32Be(&frame_[3]);

        if (isDistanceFunction(fn)) {
            data_.distance_mm = value;
            data_.timestamp_ms = now_ms;
            ++data_.sequence;
            data_.valid = true;
            ++stats_.distance_frames;
        } else if (isFaultFunction(fn)) {
            ++stats_.fault_frames;
        } else {
            ++stats_.unsupported_frames;
            return;
        }

        last_frame_ms_ = now_ms;
        has_received_frame_ = true;
    }

    void recoverAfterInvalidFrame() noexcept {
        for (std::size_t begin = 1U; begin + 1U < frame_size_; ++begin) {
            if (frame_[begin] != header_0_ || frame_[begin + 1U] != header_1_) {
                continue;
            }
            const std::size_t remaining = frame_size_ - begin;
            for (std::size_t i = 0U; i < remaining; ++i) {
                frame_[i] = frame_[begin + i];
            }
            frame_length_ = remaining;
            return;
        }

        if (frame_[frame_size_ - 1U] == header_0_) {
            frame_[0] = header_0_;
            frame_length_ = 1U;
        } else {
            frame_length_ = 0U;
        }
    }

    Data data_{};
    Stats stats_{};
    std::array<uint8_t, frame_size_> frame_{};
    std::size_t frame_length_{0U};
    uint32_t last_frame_ms_{0U};
    bool has_received_frame_{false};
};

} // namespace device
