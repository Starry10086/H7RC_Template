#include "robot/robot.hpp"
#include "components/messaging/sample.hpp"
#include "devices/motors/dji/dji_command_group.hpp"
#include "devices/motors/motor_state.hpp"
#include "platform/can/can_types.hpp"
#include "robot/data/control_input_hub.hpp"
#include "robot/data/telemetry_hub.hpp"
#include "robot/motor/motor_slot.hpp"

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
    , bmi088_{spi2, bmi088_config, bmi088_dma}
    , mtl1_{uart10, mtl1_config}
    , chassis_wheels_{chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}},
          chassis::Dji{device::DjiMotor::Config{device::DjiMotor::Type::M3508}}}
    , arm_motors_{motor::Motor<device::DmMotor>{device::DmMotor::Config{device::DmMotor::Type::DM_J4310_2EC, 0x01U}},
                  motor::Motor<device::RsMotor>{device::RsMotor::Config{device::RsMotor::Type::RS01, 0x03U}},
                  motor::Motor<device::RsMotor>{device::RsMotor::Config{device::RsMotor::Type::RS05, 0x01U}}}
    , chassis_controller_{chassis_config, wheel_pid_config}
    , arm_controller_{arm_motors_}
    , chassis_dji_tx_{can1_, device::DjiCommandGroup::m3508_m2006_201_to_204, {&chassis_wheels_[0], &chassis_wheels_[1], &chassis_wheels_[2], &chassis_wheels_[3]}}
    , joint1_tx_{can2_, arm_motors_.joint1}
    , joint2_tx_{can2_, arm_motors_.joint2}
    , joint3_tx_{can2_, arm_motors_.joint3}
    {}

bool Robot::init() noexcept {
    for(std::size_t i = 0U; i < chassis_wheels_.size(); ++i){
        if(!can1_router_.bindExact(can::IdFormat::Standard,
                                   0x201U + static_cast<std::uint32_t>(i),
                                   chassis_wheels_[i].driver())){
            return false;
        }
    }
    if(!can2_router_.bindExact(can::IdFormat::Standard,
                               0x11U,
                               arm_motors_.joint1.driver())){
        return false;
    }
    if(!can2_router_.bindMask(can::IdFormat::Extended, 
                              arm_motors_.joint2.driver().receiveRouteId(), 
                              arm_motors_.joint2.driver().receiveRouteMask(), 
                              arm_motors_.joint2.driver())){
        return false;
    }
    if(!can2_router_.bindMask(can::IdFormat::Extended, 
                              arm_motors_.joint3.driver().receiveRouteId(), 
                              arm_motors_.joint3.driver().receiveRouteMask(), 
                              arm_motors_.joint3.driver())){
        return false;
    }

    motor_tx_scheduler_.clear();
    if(!motor_tx_scheduler_.add(chassis_dji_tx_) ||
       !motor_tx_scheduler_.add(joint1_tx_) ||
       !motor_tx_scheduler_.add(joint2_tx_) ||
       !motor_tx_scheduler_.add(joint3_tx_)){
        return false;
    }
    return can1_.start() && can2_.start() && can3_.start() && 
           bmi088_.init() && mtl1_.init();
}

void Robot::armMotorOutputs() noexcept {
    // RS 电机要求先收到一帧零 MIT 命令，再停机、切换到 MIT 模式并使能。
    (void)joint1_tx_.sendZero();
    (void)joint2_tx_.sendZero();
    (void)joint3_tx_.sendZero();
    joint1_tx_.requestEnable();
    joint2_tx_.requestEnable();
    joint3_tx_.requestEnable();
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

void Robot::processControl(uint32_t now_ms, const data::ControlInputSnapshot& input) noexcept {
    chassis_controller_.process(now_ms, input, chassis_wheels_);
    arm_controller_.process(now_ms, input);
}

bool Robot::processMotorTx(uint32_t now_ms) noexcept {
    return motor_tx_scheduler_.process(now_ms);
}

void Robot::processDevices(uint32_t now_ms) noexcept {
    bmi088_.process(now_ms);
    mtl1_.process(now_ms);
}

void Robot::publishMotorTelemetry(data::TelemetryHub& telemetry) noexcept{
    const auto publish = [&](motor::MotorSlot slot, auto& motor){
        messaging::Sample<device::MotorState> sample{};
        if(motor.driver().readState(sample)){
            telemetry.publishMotor(slot, sample);
        }
    };

    for(std::size_t i = 0U; i < chassis_wheels_.size(); ++i){
        publish(static_cast<motor::MotorSlot>(i), chassis_wheels_[i]);
    }
    publish(motor::MotorSlot::joint1, arm_motors_.joint1);
    publish(motor::MotorSlot::joint2, arm_motors_.joint2);
    publish(motor::MotorSlot::joint3, arm_motors_.joint3);
}

void Robot::publishSensorTelemetry(data::TelemetryHub& telemetry) noexcept{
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
