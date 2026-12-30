#pragma once

#include "app/data_hub.hpp"
#include "app/robot_config.hpp"
#include "bsp/timebase.hpp"
#include "bsp/uart_port.hpp"
#include "devices/laser/mtl1.hpp"
#include "devices/laser/stp23.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace app {

template<typename Driver>
class LaserChannel final {
public:
    LaserChannel(LaserIndex index, bsp::UartPort& uart) noexcept
        : index_(index)
        , uart_(uart) {}

    template<typename Config>
    LaserChannel(LaserIndex index, bsp::UartPort& uart, const Config& config) noexcept
        : index_(index)
        , uart_(uart)
        , parser_(config) {}

    LaserChannel(const LaserChannel&) = delete;
    LaserChannel& operator=(const LaserChannel&) = delete;

    LaserIndex index() const noexcept { return index_; }
    bool hasSample() const noexcept { return has_latest_; }
    const bsp::Sample<LaserState>& latest() const noexcept { return latest_; }
    const Driver& driver() const noexcept { return parser_; }

    // 非阻塞排空本路串口，返回 true 表示收到新测距帧或故障帧
    bool poll(uint32_t now_ms) noexcept {
        if (uart_.consumeDiscontinuity()) {
            parser_.resetParser();
        }

        std::array<uint8_t, 128U> buf{};
        std::size_t budget = config::kLaserRxBudgetBytes;
        const uint32_t prev_dist_seq = parser_.data().sequence;

        while (budget > 0U) {
            const std::size_t chunk = (budget < buf.size()) ? budget : buf.size();
            const std::size_t num = uart_.read(buf.data(), chunk, 0U);
            if (num == 0U) {
                break;
            }
            parser_.feed(buf.data(), num, now_ms);
            budget -= num;
        }

        const auto& data = parser_.data();
        const uint32_t cur_faults = faultCount();
        const bool new_dist = data.valid && (data.sequence != prev_dist_seq);
        const bool new_fault = (cur_faults != prev_faults_);
        prev_faults_ = cur_faults;

        if (!new_dist && !new_fault) {
            return false;
        }

        latest_ = bsp::Sample<LaserState>{
            .value = LaserState{
                .distance_mm = new_dist ? data.distance_mm : 0U,
                .fault = !new_dist && new_fault,
            },
            .timestamp_ms = new_dist ? data.timestamp_ms : now_ms,
            .sequence = ++pub_seq_,
        };
        has_latest_ = true;
        return true;
    }

private:
    uint32_t faultCount() const noexcept {
        if constexpr (requires { parser_.stats().fault_frames; }) {
            return parser_.stats().fault_frames;                // MTL1
        } else if constexpr (requires { parser_.stats().frames_without_measurement; }) {
            return parser_.stats().frames_without_measurement;  // STP-23
        } else {
            return 0U;
        }
    }

    LaserIndex index_;
    bsp::UartPort& uart_;
    Driver parser_{};
    uint32_t prev_faults_{0U};
    uint32_t pub_seq_{0U};
    bsp::Sample<LaserState> latest_{};
    bool has_latest_{false};
};

} // namespace app