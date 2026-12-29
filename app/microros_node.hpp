#pragma once

#include "app/data_hub.hpp"
#include "bsp/usb_cdc.hpp"

#include <atomic>
#include <cstdint>

#if defined(APP_ENABLE_MICROROS)
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>
#include <geometry_msgs/msg/twist.h>
#endif

namespace app {

class MicroRosNode final {
public:
    MicroRosNode(bsp::UsbCdc& usb, DataHub& hub) noexcept;
    MicroRosNode(const MicroRosNode&) = delete;
    MicroRosNode& operator=(const MicroRosNode&) = delete;

    // 在 App::linkStep() 中循环调用
    void step() noexcept;

    // 供诊断任务查询当前是否已连上 Agent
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
    void onHeartbeatTimer() noexcept;
    void onCmdVel(const geometry_msgs__msg__Twist& msg) noexcept;

    static void heartbeatTimerThunk(rcl_timer_t* timer, int64_t last_call_time);
    static void cmdVelThunk(const void* msg_in, void* context);

    State state_{State::WaitingAgent};
    bool port_initialized_{false};
    uint32_t last_ping_ms_{0U};

    rcl_allocator_t allocator_{};
    rclc_support_t support_{};
    rcl_node_t node_{};
    rcl_publisher_t heartbeat_pub_{};
    rcl_subscription_t cmd_vel_sub_{};
    rcl_timer_t heartbeat_timer_{};
    rclc_executor_t executor_{};

    std_msgs__msg__Int32 heartbeat_msg_{};
    geometry_msgs__msg__Twist cmd_vel_msg_{};

    // 记录每个实体是否已成功创建，防止半初始化或重复销毁
    bool support_ok_{false};
    bool node_ok_{false};
    bool heartbeat_pub_ok_{false};
    bool cmd_vel_sub_ok_{false};
    bool heartbeat_timer_ok_{false};
    bool executor_ok_{false};
#endif

    bsp::UsbCdc& usb_;
    DataHub& hub_;
    std::atomic<bool> connected_{false};
};

} // namespace app