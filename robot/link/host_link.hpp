#pragma once

#include "components/protocol/message_ids.hpp"
#include "components/protocol/stream_decoder.hpp"
#include "components/protocol/stream_encoder.hpp"
#include "components/protocol/wire_messages.hpp"
#include "robot/motor/motor_slot.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 前向声明
namespace platform {
class UsbCdc;
}

namespace robot::control {
class ControlInputHub;
}

namespace robot::telemetry {
class TelemetryHub;
}

namespace robot::link {
    struct LinkCounters {
        std::uint16_t crc_error{0U};
        std::uint16_t cobs_error{0U};
        std::uint16_t frame_too_long{0U};
        std::uint16_t unknown_id{0U};
        std::uint16_t bad_length{0U};
        std::uint16_t bad_field{0U};

        // 保留线上统计字段，当前不再使用地址路由，保持为 0。
        std::uint16_t route_miss{0U};

        std::uint16_t tx_dropped{0U};
    };

    class HostLink final {
    public:
        HostLink(platform::UsbCdc& usb,
                 control::ControlInputHub& inputs,
                 telemetry::TelemetryHub& telemetry) noexcept;

        HostLink(const HostLink&) = delete;
        HostLink& operator=(const HostLink&) = delete;

        // 只由 LinkTask 调用：接收、解码、校验、发布输入。
        void processRx(std::uint32_t now_ms) noexcept;

        // 只由 LinkTask 调用：按周期编码遥测并写入 USB 缓冲。
        void processTx(std::uint32_t now_ms) noexcept;

        // 返回内部计数器引用，只供 LinkTask 上下文直接访问。
        const LinkCounters& counters() const noexcept {
            return counters_;
        }

    private:
        struct TxEntry {
            std::uint32_t period_ms;
            void (HostLink::*emit)() noexcept;
        };

        static constexpr std::size_t rx_budget_bytes_ = 256U;
        static constexpr std::size_t tx_entry_count_ = 4U;

        static const std::array<TxEntry, tx_entry_count_> tx_table_;

        void dispatchFrame(const protocol::FrameView& frame, std::uint32_t now_ms) noexcept;
        void accountDecodeStatus(protocol::StreamDecodeStatus status) noexcept;

        void handleChassisVelCmd(const std::uint8_t* payload,
                                 std::size_t payload_size,
                                 std::uint32_t now_ms) noexcept;
        void handleMotorCmd(protocol::MessageId id,
                            const std::uint8_t* payload,
                            std::size_t payload_size,
                            std::uint32_t now_ms) noexcept;

        void emitLaserDistance() noexcept;
        void emitMotorState() noexcept;
        void emitImuState() noexcept;
        void emitLinkStats() noexcept;

        void sendMotorState(motor::MotorSlot slot) noexcept;

        // 将 payload 编码成完整协议帧，追加到 USB 发送缓冲。
        bool sendFrame(protocol::MessageId id,
                       const std::uint8_t* payload,
                       std::size_t payload_size) noexcept;

        // 各种遥测共用的 payload 编码流程。
        template<protocol::WireMessage Wire>
        bool sendWire(protocol::MessageId id, const Wire& wire) noexcept {
            std::array<std::uint8_t, sizeof(Wire)> payload{};
            std::size_t written = 0U;

            if (!protocol::encode(wire,payload.data(),payload.size(),written)) {
                bump(counters_.tx_dropped);
                return false;
            }

            return sendFrame(id, payload.data(), written);
        }

        static void bump(std::uint16_t& counter) noexcept {
            if (counter != 0xFFFFU) {
                ++counter;
            }
        }

        platform::UsbCdc& usb_;
        control::ControlInputHub& inputs_;
        telemetry::TelemetryHub& telemetry_;

        protocol::StreamDecoder decoder_{};
        protocol::StreamEncoder encoder_{};

        LinkCounters counters_{};

        std::array<std::uint32_t, tx_entry_count_> last_tx_ms_{};
        bool tx_schedule_initialized_{false};
    };

} // namespace robot::link