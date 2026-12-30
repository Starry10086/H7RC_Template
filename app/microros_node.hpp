#pragma once

#include "app/data_hub.hpp"
#include "app/usb_cli.hpp"
#include "bsp/usb_cdc.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <array>
#include <atomic>
#include <cstdint>

#if defined(APP_ENABLE_MICROROS)
#include <geometry_msgs/msg/twist.h>
#include <h7_interfaces/msg/arm_command.h>
#include <h7_interfaces/msg/laser_range.h>
#include <h7_interfaces/msg/motor_state.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/imu.h>
#include <std_srvs/srv/set_bool.h>
#endif

namespace app {

class MicroRosNode final {
public:
    using PowerCallback = void (*)(void* ctx, ArmPowerAction action) noexcept;

    MicroRosNode(bsp::UsbCdc& usb,
                 DataHub& hub,
                 PowerCallback power_cb,
                 void* power_ctx) noexcept;
    MicroRosNode(const MicroRosNode&) = delete;
    MicroRosNode& operator=(const MicroRosNode&) = delete;

    void step() noexcept;
    bool connected() const noexcept;

private:
#if defined(APP_ENABLE_MICROROS)
    enum class State : uint8_t {
        WaitingAgent,
        AgentAvailable,
        AgentConnected,
        AgentDisconnected,
    };

    bool createEntities() noexcept;
    void destroyEntities() noexcept;
    void publishTelemetry(uint32_t now_ms) noexcept;
    void publishMotorState(uint32_t now_ms) noexcept;
    void publishImuIfUpdated(uint32_t now_ms) noexcept;
    void publishLaserIfUpdated(uint32_t now_ms) noexcept;
    void zeroAllCommands(uint32_t now_ms) noexcept;

    void onCmdVel(const geometry_msgs__msg__Twist& msg) noexcept;
    void onArmCmd(const h7_interfaces__msg__ArmCommand& msg) noexcept;
    void onArmEnable(const std_srvs__srv__SetBool_Request& req,
                     std_srvs__srv__SetBool_Response& resp) noexcept;

    static void cmdVelThunk(const void* msg_in, void* context);
    static void armCmdThunk(const void* msg_in, void* context);
    static void armEnableThunk(const void* req_in, void* resp_out, void* context);

    State state_{State::WaitingAgent};
    bool port_initialized_{false};
    TickType_t last_loop_wake_{0U};
    uint32_t consecutive_tx_errors_{0U};

    // 事件驱动发布追踪（IMU 200 Hz + 多路激光 400 Hz 无重复帧）
    bool has_last_imu_seq_{false};
    uint32_t last_imu_seq_{0U};
    std::array<bool, kLaserCount> has_last_laser_seq_{};
    std::array<uint32_t, kLaserCount> last_laser_seqs_{};
    uint8_t prev_laser_online_mask_{0U};

    rcl_allocator_t allocator_{};
    rclc_support_t support_{};
    rcl_node_t node_{};

    rcl_publisher_t motor_state_pub_{};
    rcl_publisher_t imu_pub_{};
    rcl_publisher_t laser_pub_{};

    rcl_subscription_t cmd_vel_sub_{};
    rcl_subscription_t arm_cmd_sub_{};
    rcl_service_t arm_enable_srv_{};

    rclc_executor_t executor_{};

    h7_interfaces__msg__MotorState motor_state_msg_{};
    sensor_msgs__msg__Imu imu_msg_{};
    h7_interfaces__msg__LaserRange laser_msg_{};

    geometry_msgs__msg__Twist cmd_vel_msg_{};
    h7_interfaces__msg__ArmCommand arm_cmd_msg_{};
    std_srvs__srv__SetBool_Request arm_enable_req_{};
    std_srvs__srv__SetBool_Response arm_enable_resp_{};

    // 静态字符串缓冲，避免 ROS String 动态分配
    char imu_frame_id_[16]{"imu_link"};
    char arm_resp_msg_[32]{};

    bool support_ok_{false};
    bool node_ok_{false};
    bool motor_state_pub_ok_{false};
    bool imu_pub_ok_{false};
    bool laser_pub_ok_{false};
    bool cmd_vel_sub_ok_{false};
    bool arm_cmd_sub_ok_{false};
    bool arm_enable_srv_ok_{false};
    bool executor_ok_{false};
#endif

    bsp::UsbCdc& usb_;
    DataHub& hub_;
    PowerCallback power_cb_{nullptr};
    void* power_ctx_{nullptr};
    std::atomic<bool> connected_{false};
};

} // namespace app