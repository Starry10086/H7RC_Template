#include "robot/link/host_link.hpp"

#include "components/messaging/state_topic.hpp"
#include "components/protocol/wire_messages.hpp"
#include "devices/imu/imu_state.hpp"
#include "devices/laser/laser_distance.hpp"
#include "devices/motors/motor_command.hpp"
#include "devices/motors/motor_state.hpp"

namespace robot::link{

// ---------------------------------------------------------------------------
// 分发表。加新消息就是往这里加一行 + 写一个对应的静态函数。
// ---------------------------------------------------------------------------
const std::array<HostLink::RxEntry, HostLink::rx_entry_count> HostLink::rx_table{{
    {protocol::MessageId::chassis_vel_cmd, &HostLink::handleChassisVelCmd},
    {protocol::MessageId::dji_motor_cmd,   &HostLink::handleDjiMotorCmd},
    {protocol::MessageId::dm_motor_cmd,    &HostLink::handleDmMotorCmd},
    {protocol::MessageId::rs_motor_cmd,    &HostLink::handleRsMotorCmd}
}};

const std::array<HostLink::TxEntry, HostLink::tx_entry_count> HostLink::tx_table{{
    {protocol::MessageId::laser_distance, laser_tx_period_ms,
     &HostLink::emitLaserDistance},
    {protocol::MessageId::motor_state,    motor_state_tx_period_ms,
     &HostLink::emitMotorState},
    {protocol::MessageId::imu_state,      imu_tx_period_ms,
     &HostLink::emitImuState},
    {protocol::MessageId::link_stats,     link_stats_tx_period_ms,
     &HostLink::emitLinkStats}
}};

HostLink::HostLink(platform::UsbCdc& usb, RobotTopics& topics) noexcept
    : usb_(usb)
    , topics_(topics)
    , routes_(buildMotorRoutes(topics)) {}

// ---------------------------------------------------------------------------
// RX
// ---------------------------------------------------------------------------
void HostLink::processRx(std::uint32_t now_ms) noexcept{
    protocol::FrameView frame{};

    for(std::size_t i = 0U; i < rx_budget_bytes; ++i){
        std::uint8_t byte = 0U;
        if(!usb_.popRxByte(byte)){
            return;
        }

        const protocol::StreamDecodeStatus status =
            decoder_.pushByte(byte, frame);

        if(status == protocol::StreamDecodeStatus::frame_ready){
            dispatchFrame(frame, now_ms);
        }
        else{
            accountDecodeStatus(status);
        }
    }
}

void HostLink::accountDecodeStatus(protocol::StreamDecodeStatus status) noexcept{
    switch(status){
        case protocol::StreamDecodeStatus::crc_mismatch:
            bump(counters_.crc_error);
            break;
        case protocol::StreamDecodeStatus::cobs_error:
        case protocol::StreamDecodeStatus::invalid_frame:
            bump(counters_.cobs_error);
            break;
        case protocol::StreamDecodeStatus::frame_too_long:
            bump(counters_.frame_too_long);
            break;
        case protocol::StreamDecodeStatus::no_frame:
        case protocol::StreamDecodeStatus::empty_delimiter:
        case protocol::StreamDecodeStatus::frame_ready:
            // no_frame 是攒字节的正常状态；empty_delimiter 是连续 0x00
            // 的空隙（上位机 flush 时常见），都不算错。
            break;
    }
}

void HostLink::dispatchFrame(const protocol::FrameView& frame,
                             std::uint32_t now_ms) noexcept{
    const auto id = static_cast<protocol::MessageId>(frame.message_id);

    for(const RxEntry& entry : rx_table){
        if(entry.id != id){
            continue;
        }

        // 方向校验：上位机不该把遥测发下来。表本身只列 host->dev 的消息，
        // 这条断言防止以后有人往表里错加了一条 dev->host 的。
        if(!protocol::isHostToDevice(entry.id)){
            bump(counters_.unknown_id);
            return;
        }

        // 长度校验在 handler 里由 protocol::parse() 做：要求与 sizeof(Wire)
        // 完全相等，不等就计 bad_length。这是以后改了 payload 却忘了同步
        // 上位机时的兜底。
        entry.handle(*this, frame.payload, frame.payload_size, now_ms);
        return;
    }

    bump(counters_.unknown_id);
}

void HostLink::handleChassisVelCmd(HostLink& self,
                                   const std::uint8_t* payload,
                                   std::size_t payload_size,
                                   std::uint32_t now_ms) noexcept{
    protocol::ChassisVelCmdWire wire{};
    if(!protocol::parse(payload, payload_size, wire)){
        bump(self.counters_.bad_length);
        return;
    }

    // NaN / Inf 绝不能进控制链：NaN 参与任何比较都为假，会绕过限幅逻辑。
    if(!protocol::isSane(wire)){
        bump(self.counters_.bad_field);
        return;
    }

    self.topics_.chassis.vel_cmd.publish(
        ChassisVelCmd{
            .vx_m_s      = wire.vx_m_s,
            .vy_m_s      = wire.vy_m_s,
            .omega_rad_s = wire.omega_rad_s},
        now_ms);
}

void HostLink::handleDjiMotorCmd(HostLink& self,
                                 const std::uint8_t* payload,
                                 std::size_t payload_size,
                                 std::uint32_t now_ms) noexcept{
    self.handleMotorCmd(protocol::MessageId::dji_motor_cmd,
                        payload, payload_size, now_ms);
}

void HostLink::handleDmMotorCmd(HostLink& self,
                                const std::uint8_t* payload,
                                std::size_t payload_size,
                                std::uint32_t now_ms) noexcept{
    self.handleMotorCmd(protocol::MessageId::dm_motor_cmd,
                        payload, payload_size, now_ms);
}

void HostLink::handleRsMotorCmd(HostLink& self,
                                const std::uint8_t* payload,
                                std::size_t payload_size,
                                std::uint32_t now_ms) noexcept{
    self.handleMotorCmd(protocol::MessageId::rs_motor_cmd,
                        payload, payload_size, now_ms);
}

void HostLink::handleMotorCmd(protocol::MessageId id,
                              const std::uint8_t* payload,
                              std::size_t payload_size,
                              std::uint32_t now_ms) noexcept{
    protocol::MotorCmdWire wire{};
    if(!protocol::parse(payload, payload_size, wire)){
        bump(counters_.bad_length);
        return;
    }

    // 模式必须在枚举范围内才能转换（不能盲转），且所有控制参数都必须是
    // 有限值——NaN / Inf 进到电机命令里会污染整条控制链。
    if(!protocol::isSane(wire)){
        bump(counters_.bad_field);
        return;
    }

    const MotorRoute* route =
        findMotorRoute(routes_, id, wire.can_bus, wire.bus_id);
    if(route == nullptr || route->command_topic == nullptr){
        bump(counters_.route_miss);
        return;
    }

    // 类型断言：填了具体类型就必须和实配一致，防止上位机配置写错后悄悄控错电机。
    if(wire.motor_type != protocol::any_motor_type &&
       wire.motor_type != route->expected_motor_type){
        bump(counters_.bad_field);
        return;
    }

    route->command_topic->publish(
        device::MotorCommand{
            .mode      = static_cast<device::MotorCommandMode>(wire.mode),
            .pos_rad   = wire.pos_rad,
            .vel_rad_s = wire.vel_rad_s,
            .torque_nm = wire.torque_nm,
            .kp        = wire.kp,
            .kd        = wire.kd},
        now_ms);

    // 底盘轮被直控时记下时间，让速度环这一拍别覆盖它。
    if(route->wheel_slot < wheel_count){
        wheel_direct_ms_[route->wheel_slot] = now_ms;
        wheel_direct_valid_[route->wheel_slot] = true;
    }
}

std::uint8_t HostLink::wheelDirectMask(std::uint32_t now_ms) const noexcept{
    std::uint8_t mask = 0U;

    for(std::size_t i = 0U; i < wheel_count; ++i){
        if(!wheel_direct_valid_[i]){
            continue;
        }

        const std::uint32_t age_ms =
            static_cast<std::uint32_t>(now_ms - wheel_direct_ms_[i]);
        if(age_ms <= wheel_direct_hold_ms){
            mask |= static_cast<std::uint8_t>(1U << i);
        }
    }

    return mask;
}

// ---------------------------------------------------------------------------
// TX
// ---------------------------------------------------------------------------
void HostLink::processTx(std::uint32_t now_ms) noexcept{
    // 没连上就不组帧，省掉无谓的编码开销；连上后会自然重新开始推送。
    if(!usb_.hostReady()){
        if(tx_schedule_initialized_){
            // 诊断计数按一次 USB 会话统计；断开后不把上一次会话的 drop 带到
            // 新会话，便于判断当前连接是否仍在丢帧。
            counters_ = {};
        }
        tx_schedule_initialized_ = false;
        return;
    }

    // USB 刚完成枚举时，各 StateTopic 可能已经有数据，而 last_tx_ms_ 仍为
    // 0。若直接比较 elapsed，会在同一拍把所有遥测全部塞进发送缓冲。先建立
    // 基准，后续按每条消息自己的周期发送，避免上电/重连瞬间的突发丢帧。
    if(!tx_schedule_initialized_){
        last_tx_ms_.fill(now_ms);
        tx_schedule_initialized_ = true;
        return;
    }

    for(std::size_t i = 0U; i < tx_table.size(); ++i){
        const TxEntry& entry = tx_table[i];

        const std::uint32_t elapsed_ms =
            static_cast<std::uint32_t>(now_ms - last_tx_ms_[i]);
        if(elapsed_ms < entry.period_ms){
            continue;
        }

        last_tx_ms_[i] = now_ms;
        entry.emit(*this, now_ms);
    }
}

bool HostLink::sendFrame(protocol::MessageId id,
                         const std::uint8_t* payload,
                         std::size_t payload_size) noexcept{
    const protocol::StreamEncodeStatus status =
        encoder_.encodeFrame(static_cast<std::uint8_t>(id),
                             payload,
                             payload_size);
    if(status != protocol::StreamEncodeStatus::ok){
        bump(counters_.tx_dropped);
        return false;
    }

    if(!usb_.appendTx(encoder_.wire(), encoder_.wireSize())){
        // 发送缓冲满：上位机没在读，或者遥测配得太快了。
        bump(counters_.tx_dropped);
        return false;
    }

    return true;
}

void HostLink::emitLaserDistance(HostLink& self, std::uint32_t now_ms) noexcept{

    messaging::StateSample<device::LaserDistance> sample{};
    if(!self.topics_.mtl1_distance.read(sample)){
        return;
    }

    const protocol::LaserDistanceWire wire{
        .distance_mm = sample.value.distance_mm
    };

    std::array<std::uint8_t, sizeof(protocol::LaserDistanceWire)> payload{};
    std::size_t written = 0U;
    if(!protocol::encode(wire, payload.data(), payload.size(), written)){
        bump(self.counters_.tx_dropped);
        return;
    }

    self.sendFrame(protocol::MessageId::laser_distance, payload.data(), written);
}

void HostLink::emitMotorState(HostLink& self, std::uint32_t now_ms) noexcept{
    (void)now_ms;

    // 一行 TX 表项发多帧：路由表里每个电机各一帧。
    for(const MotorRoute& route : self.routes_){
        self.sendMotorState(route);
    }
}

void HostLink::sendMotorState(const MotorRoute& route) noexcept{
    if(route.state_topic == nullptr){
        return;
    }

    messaging::StateSample<device::MotorState> sample{};
    if(!route.state_topic->read(sample)){
        return;
    }

    const protocol::MotorStateWire wire{
        .can_bus       = route.can_bus,
        .bus_id        = route.bus_id,
        .pos_rad       = sample.value.pos_rad,
        .vel_rad_s     = sample.value.vel_rad_s,
        .torque_nm     = sample.value.torque_nm,
        .temperature_c = sample.value.temperature_c,
        .fault_code    = sample.value.fault_code
    };

    std::array<std::uint8_t, sizeof(protocol::MotorStateWire)> payload{};
    std::size_t written = 0U;
    if(!protocol::encode(wire, payload.data(), payload.size(), written)){
        bump(counters_.tx_dropped);
        return;
    }

    sendFrame(protocol::MessageId::motor_state, payload.data(), written);
}

void HostLink::emitImuState(HostLink& self, std::uint32_t now_ms) noexcept{

    messaging::StateSample<device::ImuState> sample{};
    if(!self.topics_.imu_state.read(sample)){
        return;
    }

    const protocol::ImuStateWire wire{
        .accel_x_m_s2 = sample.value.accel_m_s2[0],
        .accel_y_m_s2 = sample.value.accel_m_s2[1],
        .accel_z_m_s2 = sample.value.accel_m_s2[2],
        .gyro_x_rad_s = sample.value.gyro_rad_s[0],
        .gyro_y_rad_s = sample.value.gyro_rad_s[1],
        .gyro_z_rad_s = sample.value.gyro_rad_s[2],
        .fault_code   = sample.value.fault_code
    };

    std::array<std::uint8_t, sizeof(protocol::ImuStateWire)> payload{};
    std::size_t written = 0U;
    if(!protocol::encode(wire, payload.data(), payload.size(), written)){
        bump(self.counters_.tx_dropped);
        return;
    }

    self.sendFrame(protocol::MessageId::imu_state, payload.data(), written);
}

void HostLink::emitLinkStats(HostLink& self, std::uint32_t now_ms) noexcept{
    const protocol::LinkStatsWire wire{
        .crc_error      = self.counters_.crc_error,
        .cobs_error     = self.counters_.cobs_error,
        .frame_too_long = self.counters_.frame_too_long,
        .unknown_id     = self.counters_.unknown_id,
        .bad_length     = self.counters_.bad_length,
        .bad_field      = self.counters_.bad_field,
        .route_miss     = self.counters_.route_miss,
        .tx_dropped     = self.counters_.tx_dropped
    };

    std::array<std::uint8_t, sizeof(protocol::LinkStatsWire)> payload{};
    std::size_t written = 0U;
    if(!protocol::encode(wire, payload.data(), payload.size(), written)){
        bump(self.counters_.tx_dropped);
        return;
    }

    self.sendFrame(protocol::MessageId::link_stats, payload.data(), written);
}

}
