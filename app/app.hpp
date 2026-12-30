#pragma once

#include "app/board.hpp"
#include "app/chassis.hpp"
#include "app/data_hub.hpp"
#include "app/motor_adapter.hpp"
#include "app/robot_config.hpp"
#include "app/usb_cli.hpp"
#include "app/microros_node.hpp"
#include "laser_channel.hpp"

#include "devices/imu/bmi088.hpp"
#include "devices/laser/mtl1.hpp"
#include "devices/motors/dji_motor.hpp"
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

    // RTOS 任务的业务步进函数
    void controlTick() noexcept;
    void sensorStep(uint32_t now_ms) noexcept;
    void laserStep(uint32_t now_ms) noexcept;
    void linkStep() noexcept;
    void diagnosticsStep() noexcept;

    DataHub& dataHub() noexcept { return data_hub_; }
    const DataHub& dataHub() const noexcept { return data_hub_; }
    void requestArmPower(ArmPowerAction action) noexcept;

private:
    void handleArmPowerRequest() noexcept;
    void applyArmCommands(const ControlInputSnapshot& input) noexcept;
    void publishMotorTelemetry() noexcept;

    Board& board_;
    DataHub data_hub_{};

    device::Bmi088 bmi088_;
    uint32_t last_bmi_retry_ms_{0U};

    LaserChannel<device::MTL1> laser_front_;
    LaserChannel<device::Stp23> laser_back_;

    // 底盘与机械臂电机（同级继承 MotorBase，MIT 电机收发一体）
    ChassisController::Wheels chassis_wheels_;
    DjiMotor joint1_;                  // GM6020 (CAN2, ID=5, rx=0x209, tx=0x2FE[0])
    MitMotor<device::RsMotor> joint2_; // RS01   (CAN2, ID=3)
    MitMotor<device::DmMotor> joint3_; // DM4310 (CAN2, cmd=0x03, master=0x23)

    ChassisController chassis_;
    UsbCli usb_cli_;
    MicroRosNode microros_node_;

    bool initialized_{false};
    std::atomic<uint8_t> arm_power_request_{0U};
    std::atomic<uint32_t> motor_tx_failed_ticks_{0U};
};

App& instance() noexcept;

} // namespace app
