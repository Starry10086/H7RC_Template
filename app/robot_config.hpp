#pragma once

// 整机硬件映射、几何尺寸、控制参数与超时阈值集中配置。
// 换车、调 PID 或修改 CAN ID / 片选引脚时优先只修改本文件。

#include "devices/motors/dji_motor.hpp"
#include "main.h"

#include <cstddef>
#include <cstdint>

namespace app {

enum class ChassisType : uint8_t {
    Mecanum,
    Omni4,
};

struct ChassisConfig {
    ChassisType type{ChassisType::Mecanum};
    float wheel_radius_m{0.076f};
    float half_wheel_base_m{0.2f};
    float half_wheel_track_m{0.2f};
    float max_wheel_vel_rad_s{40.0f};
};

struct WheelPidConfig {
    double kp{0.5};
    double ki{0.0};
    double kd{0.0};
    double max_torque_nm{3.0};
    double integral_limit{0.0};
};

namespace config {

// ======================== 超时与周期阈值 ========================
inline constexpr uint32_t kMotorCommandTimeoutMs = 100U;
inline constexpr uint32_t kMotorFeedbackTimeoutMs = 100U;
inline constexpr uint32_t kChassisCommandTimeoutMs = 100U;

// ======================== 传感器配置 ========================
inline GPIO_TypeDef* const kBmi088AccelCsPort = GPIOC;
inline constexpr uint16_t kBmi088AccelCsPin = GPIO_PIN_0;
inline GPIO_TypeDef* const kBmi088GyroCsPort = GPIOC;
inline constexpr uint16_t kBmi088GyroCsPin = GPIO_PIN_3;

inline constexpr uint32_t kBmi088SpiTimeoutMs = 5U;
inline constexpr uint32_t kBmi088RetryPeriodMs = 500U;
inline constexpr uint32_t kBmi088OfflineTimeoutMs = 100U;
inline constexpr uint8_t kBmi088MaxConsecutiveErrors = 10U;

// ======================== 激光测据配置 ========================
inline constexpr std::size_t kActiveLaserCount = 2U;
inline constexpr std::size_t kLaserRxBudgetBytes = 512U;
inline constexpr uint32_t kLaserOfflineTimeoutMs = 1000U;

// ======================== CAN 电机地址映射 ========================
inline constexpr uint32_t kChassisDjiBaseRxId = 0x201U;
inline constexpr auto kChassisDjiTxGroup = device::DjiMotor::CommandGroup::M3508_M2006_1_4;

// 关节 1: DJI GM6020 (ID=5 -> 反馈 ID 0x209，电压模式控制帧 0x2FF 槽位 0)
inline constexpr uint8_t kJoint1Gm6020Id = 5U;
inline constexpr uint32_t kJoint1Gm6020RxId = 0x204U + kJoint1Gm6020Id; // 0x209
inline constexpr auto kJoint1Gm6020Type = device::DjiMotor::Type::GM6020_VOLTAGE;
inline constexpr auto kJoint1Gm6020TxGroup = device::DjiMotor::CommandGroup::GM6020_Voltage_5_7;
inline constexpr std::size_t kJoint1Gm6020Slot = 0U; // ID 5~7 对应槽位 0~2

// 关节 2: RobStride RS01 (ID=3)
inline constexpr uint8_t kJoint2Rs01Id = 0x03U;

// 关节 3: 达妙 DM4310 (CAN_ID=3, MasterID=0x23)
inline constexpr uint16_t kJoint3DmCmdId = 0x03U;
inline constexpr uint32_t kJoint3DmRxId = 0x23U;

// ======================== 底盘几何与轮速 PID ========================
inline constexpr ChassisConfig kChassis{
    .type = ChassisType::Mecanum,
    .wheel_radius_m = 0.076f,
    .half_wheel_base_m = 0.2f,
    .half_wheel_track_m = 0.2f,
    .max_wheel_vel_rad_s = 40.0f,
};

inline constexpr WheelPidConfig kWheelPid{
    .kp = 0.5,
    .ki = 0.0,
    .kd = 0.0,
    .max_torque_nm = 3.0,
    .integral_limit = 0.0,
};

} // namespace config

} // namespace app
