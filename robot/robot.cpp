#include "robot/robot.hpp"
#include "components/messaging/sample.hpp"
#include "devices/motors/dji/dji_command_group.hpp"
#include "devices/motors/motor_state.hpp"
#include "platform/can/can_types.hpp"
#include "robot/control/control_input_hub.hpp"
#include "robot/motor/motor_slot.hpp"
#include "robot/telemetry/telemetry_hub.hpp"

#include <cstddef>
#include <stdint.h>

namespace robot {

constexpr ChassisConfig chassis_config{
    .type = ChassisType::Mecanum,
    .wheel_radius_m = 0.076f,
    .half_wheel_base_m = 0.2f,
    .half_wheel_track_m = 0.2f,
    .max_wheel_vel_rad_s = 40.0f
};

constexpr WheelPidConfig wheel_pid_config{
    .kp = 0.5,
    .ki = 0.0,
    .kd = 0.0,
    .max_torque_nm = 3.0,
    .integral_limit = 0.0,
};

Robot::Robot(platform::CanBus& can1,
             platform::CanBus& can2,
             platform::CanBus& can3,
             platform::SpiBus& spi2,
             platform::UartPort& uart10,
             device::Bmi088DmaStorage& bmi088_dma,
             const device::Bmi088Config& bmi088_config,
             const device::MTL1Config& mtl1_config) noexcept
    : can1_(can1)
    , can2_(can2)
    , can3_(can3)
    , chassis_wheels_{chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}}}
    , rs01_{device::RsMotor::Config{device::RsMotor::Type::RS01, 0x03U}.set_host_id(0xFDU)}
    , dm4310_{device::DmMotor::Config{device::DmMotor::Type::DM_J4310_2EC,0x01U}.set_control_mode(device::DmMotor::ControlMode::MIT)}
    , bmi088_{spi2, bmi088_config, bmi088_dma}
    , mtl1_{uart10, mtl1_config}
    , chassis_controller_{chassis_config, wheel_pid_config}
    , chassis_dji_tx_{can2_, device::DjiCommandGroup::m3508_m2006_201_to_204, {&chassis_wheels_[0], &chassis_wheels_[1], &chassis_wheels_[2], &chassis_wheels_[3]}}
    , rs01_tx{can2_, rs01_}
    , dm4310_tx_{can2_, dm4310_}
    {}

bool Robot::init() noexcept {
    for(std::size_t i = 0U; i < chassis_wheels_.size(); ++i){
        if(!can2_router_.bindExact(can::IdFormat::Standard,
                                   0x201U + static_cast<std::uint32_t>(i),
                                   chassis_wheels_[i].driver())){
            return false;
        }
    }
    if(!can2_router_.bindMask(can::IdFormat::Extended, 
                              rs01_.driver().receiveRouteId(), 
                              rs01_.driver().receiveRouteMask(), 
                              rs01_.driver())){
        return false;
    }
    if(!can2_router_.bindExact(can::IdFormat::Standard,
                               0x11U,
                               dm4310_.driver())){
        return false;
    }

    motor_tx_scheduler_.clear();
    if(!motor_tx_scheduler_.add(chassis_dji_tx_) ||
       !motor_tx_scheduler_.add(rs01_tx) ||
       !motor_tx_scheduler_.add(dm4310_tx_)){
        return false;
    }
    return can1_.start() && can2_.start() && can3_.start() && 
           bmi088_.init() && mtl1_.init();
}

void Robot::armMotorOutputs() noexcept {
    rs01_tx.requestEnable();
    dm4310_tx_.requestEnable();
}

void Robot::processCanBus(platform::CanBus& bus, CanRouter& router) noexcept {
    can::Frame frame{};
    for(std::size_t count = 0U; count < CanRouter_size && bus.popReceived(frame); ++count){
        router.dispatch(frame);
    }

}

void Robot::processCanRx() noexcept {
    processCanBus(can1_, can1_router_);
    processCanBus(can2_, can2_router_);
    processCanBus(can3_, can3_router_);
}

void Robot::processControl(uint32_t now_ms, const control::ControlInputSnapshot& input) noexcept {
    chassis_controller_.process(now_ms, input, chassis_wheels_);
    const auto apply_mit = [&](motor::MotorSlot slot, auto& motor){
        motor.clearCommand();
        const std::size_t index = static_cast<std::size_t>(slot);
        if(!input.motors_valid[index]){
            return;
        }
        const auto& sample = input.motors[index];
        if(sample.value.mode != device::MotorCommandMode::Mit){
            return;
        }
        motor.setCommand(sample.value, sample.timestamp_ms);
    };

    apply_mit(motor::MotorSlot::rs01, rs01_);
    apply_mit(motor::MotorSlot::dm4310, dm4310_);
}

bool Robot::processMotorTx(uint32_t now_ms) noexcept {
    return motor_tx_scheduler_.process(now_ms);
}

void Robot::processDevices(uint32_t now_ms) noexcept {
    bmi088_.process(now_ms);
    mtl1_.process(now_ms);
}

void Robot::publishMotorTelemetry(telemetry::TelemetryHub& telemetry) noexcept{
    const auto publish = [&](motor::MotorSlot slot, auto& motor){
        messaging::Sample<device::MotorState> sample{};
        if(motor.driver().readState(sample)){
            telemetry.publishMotor(slot, sample);
        }
    };

    for(std::size_t i = 0U; i < chassis_wheels_.size(); ++i){
        publish(static_cast<motor::MotorSlot>(i), chassis_wheels_[i]);
    }
    publish(motor::MotorSlot::rs01, rs01_);
    publish(motor::MotorSlot::dm4310, dm4310_);
}

void Robot::publishSensorTelemetry(telemetry::TelemetryHub& telemetry) noexcept{
    messaging::Sample<device::ImuState> imu_sample{};
    if(bmi088_.readState(imu_sample)){
        telemetry.publishImu(imu_sample);
    }

    messaging::Sample<device::LaserDistance> laser_sample{};
    if(mtl1_.readState(laser_sample)){
        telemetry.publishLaser(laser_sample);
    }
}

} // namespace robot
