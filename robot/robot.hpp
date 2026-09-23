#pragma once

#include "devices/imu/bmi088.hpp"
#include "devices/laser/MTL1.hpp"
#include "devices/laser/stp23.hpp"
#include "devices/motors/dm/dm_motor.hpp"
#include "devices/motors/robostride/rs_motor.hpp"

#include "platform/can/can_router.hpp"
#include "platform/stm32/can_bus.hpp"
#include "platform/stm32/i2c_bus.hpp"
#include "platform/stm32/spi_bus.hpp"

#include "robot/mechanisms/chassis/chassis_controller.hpp"
#include "robot/mechanisms/arm/arm.hpp"
#include "robot/data/control_input_hub.hpp"
#include "robot/motor/motor.hpp"
#include "robot/motor/dji_group_tx.hpp"
#include "robot/motor/mit_motor_tx.hpp"
#include "robot/motor/motor_tx_scheduler.hpp"
#include "robot/data/telemetry_hub.hpp"

#include <cstddef>
#include <stdint.h>

namespace robot{
    using motor::Motor;
    using motor::DjiGroupTx;
    using motor::MitMotorTx;
    using motor::MotorTxScheduler;
    using device::Bmi088;
    using device::MTL1;
    using device::Stp23;
    using device::Bmi088DmaStorage;
    using device::Bmi088Config;
    using device::MTL1Config;
    using platform::CanBus;
    using platform::SpiBus;
    using platform::UartPort;
    using platform::I2cBus;
    using data::TelemetryHub;
    using data::ControlInputHub;
    using data::ControlInputSnapshot;
    using chassis::ChassisController;
    using chassis::Wheels;
    using chassis::ChassisType;
    using chassis::ChassisConfig;
    using chassis::WheelPidConfig;
    using arm::ArmController;
    using arm::ArmMotors;
class Robot final{
public:
    Robot(CanBus& can1,
          CanBus& can2,
          CanBus& can3,
          SpiBus& spi2,
          UartPort& uart10,
          Bmi088DmaStorage& bmi088_dma,
          const Bmi088Config& bmi088_config,
          const MTL1Config& mtl1_config) noexcept;

    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;

    bool init() noexcept;
    void armMotorOutputs() noexcept;
    void processCanRx() noexcept;
    bool processMotorTx(uint32_t now_ms) noexcept;
    void processDevices(uint32_t now_ms) noexcept;
    void processControl(uint32_t now_ms, const ControlInputSnapshot& input) noexcept;
    void publishMotorTelemetry(TelemetryHub& telemetry) noexcept;
    void publishSensorTelemetry(TelemetryHub& telemetry) noexcept;
private:
    constexpr static std::size_t CanRouter_size = 16U; // 每个CAN总线最多绑定16条路由,可以调整大小
    constexpr static std::size_t MotorTx_Scheduler_size = 8U;  // 电机TX调度器最多同时调度8个电机发送任务,可以调整大小
    using CanRouter = can::Router<CanRouter_size>; 

    static void processCanBus(CanBus& bus, CanRouter& router) noexcept;

    CanBus& can1_;
    CanBus& can2_;
    CanBus& can3_;
    CanRouter can1_router_{};
    CanRouter can2_router_{};
    CanRouter can3_router_{};

    Bmi088 bmi088_;
    MTL1 mtl1_;
    
    Wheels chassis_wheels_;
    ArmMotors arm_motors_;
    
    ChassisController chassis_controller_;
    ArmController arm_controller_;

    // 电机发送调度器,发送CAN帧
    DjiGroupTx chassis_dji_tx_;
    MitMotorTx<device::DmMotor> joint1_tx_; // 关节1 DM4310
    MitMotorTx<device::RsMotor> joint2_tx_; // 关节2 RS01,ID为0x03
    MitMotorTx<device::RsMotor> joint3_tx_; // 关节3 RS05,ID为0x01
    MotorTxScheduler<MotorTx_Scheduler_size> motor_tx_scheduler_;
};

}
