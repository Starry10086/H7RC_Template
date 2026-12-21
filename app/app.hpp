#pragma once

#include "app/board.hpp"
#include "app/chassis.hpp"
#include "app/data_hub.hpp"
#include "app/motor_adapter.hpp"

#include "devices/imu/bmi088.hpp"
#include "devices/laser/mtl1.hpp"
#include "devices/motors/dm_motor.hpp"
#include "devices/motors/rs_motor.hpp"

#include <atomic>
#include <cstdint>

namespace app {

class App final {
public:
    App() noexcept;
    App(const App&) = delete;
    App& operator=(const App&) = delete;

    // 调度器启动前初始化：外设对象、CAN 订阅路由、电机使能请求
    bool init() noexcept;

    // 调度器启动后在 SensorTask 中调用：使用信号量与 vTaskDelay 初始化 SPI 传感器
    void initSensors() noexcept;

    // 4 个 RTOS 任务的业务步进函数
    void controlTick(uint32_t now_ms) noexcept;
    void sensorStep(uint32_t now_ms) noexcept;
    void linkStep(uint32_t now_ms) noexcept;
    void diagnosticsStep() noexcept;

    DataHub& dataHub() noexcept { return data_hub_; }
    const DataHub& dataHub() const noexcept { return data_hub_; }

private:
    void applyArmCommands(const ControlInputSnapshot& input) noexcept;
    void publishMotorTelemetry() noexcept;
    void drainLaserUart(uint32_t now_ms) noexcept;

    Board& board_;
    DataHub data_hub_{};

    // 传感器（0 耦合驱动实例）
    device::Bmi088 bmi088_;
    device::MTL1 mtl1_{};

    // 底盘与机械臂电机节点
    ChassisController::Wheels chassis_wheels_;
    MotorNode<device::DmMotor> joint1_; // DM4310 (CAN2, cmd 0x01, fb 0x11)
    MotorNode<device::RsMotor> joint2_; // RS01   (CAN2, ID 0x03)
    MotorNode<device::RsMotor> joint3_; // RS05   (CAN2, ID 0x01)

    ChassisController chassis_;

    // CAN 发送节点（直接调用，无多余调度器间接层）
    DjiGroupTx chassis_tx_;
    MitMotorTx<device::DmMotor> joint1_tx_;
    MitMotorTx<device::RsMotor> joint2_tx_;
    MitMotorTx<device::RsMotor> joint3_tx_;

    bool initialized_{false};
    std::atomic<uint32_t> motor_tx_failed_ticks_{0U};
};

App& instance() noexcept;

} // namespace app
