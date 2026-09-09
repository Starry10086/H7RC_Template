#include "components/protocol/message_ids.hpp"
#include "components/protocol/stream_decoder.hpp"
#include "components/protocol/stream_encoder.hpp"
#include "components/protocol/wire_messages.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

template<typename Wire>
void roundTrip(protocol::MessageId id, const Wire& expected) {
    std::uint8_t payload[sizeof(Wire)]{};
    std::size_t payload_size = 0U;
    assert(protocol::encode(expected, payload, sizeof(payload), payload_size));

    protocol::StreamEncoder encoder;
    assert(encoder.encodeFrame(static_cast<std::uint8_t>(id), payload, payload_size) ==
           protocol::StreamEncodeStatus::ok);

    protocol::StreamDecoder decoder;
    protocol::FrameView frame{};
    bool got_frame = false;
    for(std::size_t i = 0U; i < encoder.wireSize(); ++i){
        const auto status = decoder.pushByte(encoder.wire()[i], frame);
        if(status == protocol::StreamDecodeStatus::frame_ready){
            got_frame = true;
        }
    }
    assert(got_frame);
    assert(frame.message_id == static_cast<std::uint8_t>(id));

    Wire actual{};
    assert(protocol::parse(frame.payload, frame.payload_size, actual));
    assert(std::memcmp(&actual, &expected, sizeof(Wire)) == 0);
}

} // namespace

int main() {
    roundTrip(protocol::MessageId::chassis_vel_cmd,
              protocol::ChassisVelCmdWire{1.25F, -0.5F, 2.0F});
    roundTrip(protocol::MessageId::laser_distance,
              protocol::LaserDistanceWire{1234U});
    roundTrip(protocol::MessageId::imu_state,
              protocol::ImuStateWire{1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F, 7U});
    roundTrip(protocol::MessageId::link_stats,
              protocol::LinkStatsWire{0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U});

    protocol::ChassisVelCmdWire value{};
    std::uint8_t bad_payload[sizeof(value) - 1U]{};
    assert(!protocol::parse(bad_payload, sizeof(bad_payload), value));
    assert(protocol::isSane(protocol::ChassisVelCmdWire{0.0F, 0.0F, 0.0F}));
    assert(!protocol::isSane(protocol::ChassisVelCmdWire{
        NAN, 0.0F, 0.0F}));

    std::puts("protocol tests passed: COBS split/CRC and all requested payload layouts");
    return 0;
}
