#include "app/microros_node.hpp"

#if defined(APP_ENABLE_MICROROS)

#include "app/microros_port.hpp"
#include "bsp/log.hpp"
#include "bsp/timebase.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <rmw_microros/rmw_microros.h>

#include <algorithm>
#include <cmath>

namespace app {

namespace {

constexpr uint32_t kWaitUsbDelayMs = 100U;
constexpr uint32_t kRetryPingDelayMs = 200U;
constexpr uint32_t kSpinTimeoutMs = 20U;
constexpr uint32_t kKeepAlivePeriodMs = 1000U;
constexpr uint32_t kHeartbeatPeriodMs = 1000U;
constexpr int kPingTimeoutMs = 100;
constexpr int kTimeSyncTimeoutMs = 1000;

// 速度安全限幅
constexpr float kMaxChassisVelMS = 1.5f;
constexpr float kMaxChassisOmegaRadS = 3.0f;

MicroRosNode* g_active_node = nullptr;
} // namespace

MicroRosNode::MicroRosNode(bsp::UsbCdc& usb, DataHub& hub) noexcept
    : usb_(usb)
    , hub_(hub) {}

bool MicroRosNode::connected() const noexcept {
    return connected_.load(std::memory_order_acquire);
}

void MicroRosNode::step() noexcept {
    // 首次进入时注册 FreeRTOS 分配器与 USB CDC Custom Transport
    if (!port_initialized_) {
        if (!microros_port::init(usb_)) {
            LOG_ERROR("micro-ROS port init failed");
            vTaskDelay(pdMS_TO_TICKS(500U));
            return;
        }
        port_initialized_ = true;
    }

    // 四状态自动重连状态机
    switch (state_) {
        case State::WaitingAgent: {
            if (!usb_.hostReady()) {
                vTaskDelay(pdMS_TO_TICKS(kWaitUsbDelayMs));
                return;
            }
            if (rmw_uros_ping_agent(kPingTimeoutMs, 1U) == RMW_RET_OK) {
                state_ = State::AgentAvailable;
            } 
            else {
                vTaskDelay(pdMS_TO_TICKS(kRetryPingDelayMs));
            }
        }
        break;
        case State::AgentAvailable: {
            if (createEntities()) {
                connected_.store(true, std::memory_order_release);
                last_ping_ms_ = bsp::nowMs();
                state_ = State::AgentConnected;
                LOG_INFO("micro-ROS connected (time_sync=%u)",
                         rmw_uros_epoch_synchronized() ? 1U : 0U);
            } 
            else {
                LOG_WARN("micro-ROS entity creation failed, retrying");
                destroyEntities();
                vTaskDelay(pdMS_TO_TICKS(kRetryPingDelayMs));
                state_ = State::WaitingAgent;
            }
        }
        break;
        case State::AgentConnected: {
            if (!usb_.hostReady()) {
                state_ = State::AgentDisconnected;
                break;
            }

            // 阻塞等待最多 20 ms 处理收到的订阅消息与到期定时器
            rclc_executor_spin_some(&executor_, RCL_MS_TO_NS(kSpinTimeoutMs));

            // 每 1 秒做一次心跳保活检测，识别上位机 Agent 意外退出
            const uint32_t now_ms = bsp::nowMs();
            if ((now_ms - last_ping_ms_) >= kKeepAlivePeriodMs) {
                last_ping_ms_ = now_ms;
                if (rmw_uros_ping_agent(kPingTimeoutMs, 1U) != RMW_RET_OK) {
                    state_ = State::AgentDisconnected;
                }
            }
        }
        break;
        case State::AgentDisconnected: {
            connected_.store(false, std::memory_order_release);
            // 底盘速度清零
            hub_.publishChassisCmd(ChassisVelCmd{}, bsp::nowMs());
            destroyEntities();

            const auto mem = microros_port::allocatorStats();
            LOG_WARN("micro-ROS disconnected (heap cur=%lu peak=%lu fail=%lu)",
                     static_cast<unsigned long>(mem.current_bytes),
                     static_cast<unsigned long>(mem.peak_bytes),
                     static_cast<unsigned long>(mem.failed_count));

            state_ = State::WaitingAgent;
            vTaskDelay(pdMS_TO_TICKS(kRetryPingDelayMs));
        }
        break;
    }
}

bool MicroRosNode::createEntities() noexcept {
    allocator_ = rcl_get_default_allocator();
    support_ = rclc_support_t{};
    node_ = rcl_get_zero_initialized_node();
    heartbeat_pub_ = rcl_get_zero_initialized_publisher();
    cmd_vel_sub_ = rcl_get_zero_initialized_subscription();
    heartbeat_timer_ = rcl_get_zero_initialized_timer();
    executor_ = rclc_executor_get_zero_initialized_executor();
    heartbeat_msg_ = {};
    cmd_vel_msg_ = {};

    if (rclc_support_init(&support_, 0, nullptr, &allocator_) != RCL_RET_OK) {
        return false;
    }
    support_ok_ = true;

    if (rclc_node_init_default(&node_, "h7_robot", "", &support_) != RCL_RET_OK) {
        return false;
    }
    node_ok_ = true;

    if (rclc_publisher_init_default(
            &heartbeat_pub_,
            &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
            "heartbeat") != RCL_RET_OK) {
        return false;
    }
    heartbeat_pub_ok_ = true;

    if (rclc_subscription_init_default(
            &cmd_vel_sub_,
            &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "cmd_vel") != RCL_RET_OK) {
        return false;
    }
    cmd_vel_sub_ok_ = true;

    g_active_node = this;
    if (rclc_timer_init_default2(
            &heartbeat_timer_,
            &support_,
            RCL_MS_TO_NS(kHeartbeatPeriodMs),
            &MicroRosNode::heartbeatTimerThunk,
            true) != RCL_RET_OK) {
        return false;
    }
    heartbeat_timer_ok_ = true;

    // 句柄总数 = 1 (heartbeat_timer) + 1 (cmd_vel_sub) = 2
    // 订阅、定时器、服务、客户端都算作句柄
    if (rclc_executor_init(&executor_, &support_.context, 2U, &allocator_) != RCL_RET_OK) {
        return false;
    }
    executor_ok_ = true;

    if (rclc_executor_add_timer(&executor_, &heartbeat_timer_) != RCL_RET_OK) {
        return false;
    }

    if (rclc_executor_add_subscription_with_context(
            &executor_,
            &cmd_vel_sub_,
            &cmd_vel_msg_,
            &MicroRosNode::cmdVelThunk,
            this,
            ON_NEW_DATA) != RCL_RET_OK) {
        return false;
    }

    // 与上位机对时（失败也不阻断连接，后续发带时间戳的消息时再判断）
    rmw_uros_sync_session(kTimeSyncTimeoutMs);
    return true;
}

void MicroRosNode::destroyEntities() noexcept {
    // 按创建逆序清理，防止内存泄漏
    if (executor_ok_) {
        rclc_executor_fini(&executor_);
        executor_ok_ = false;
    }
    if (heartbeat_timer_ok_) {
        rcl_timer_fini(&heartbeat_timer_);
        heartbeat_timer_ok_ = false;
    }
    if (cmd_vel_sub_ok_) {
        rcl_subscription_fini(&cmd_vel_sub_, &node_);
        cmd_vel_sub_ok_ = false;
    }
    if (heartbeat_pub_ok_) {
        rcl_publisher_fini(&heartbeat_pub_, &node_);
        heartbeat_pub_ok_ = false;
    }
    if (node_ok_) {
        rcl_node_fini(&node_);
        node_ok_ = false;
    }
    if (support_ok_) {
        rclc_support_fini(&support_);
        support_ok_ = false;
    }
    if (g_active_node == this) {
        g_active_node = nullptr;
    }
}

void MicroRosNode::onHeartbeatTimer() noexcept {
    ++heartbeat_msg_.data;
    rcl_publish(&heartbeat_pub_, &heartbeat_msg_, nullptr);
}

void MicroRosNode::onCmdVel(const geometry_msgs__msg__Twist& msg) noexcept {
    const float vx = static_cast<float>(msg.linear.x);
    const float vy = static_cast<float>(msg.linear.y);
    const float omega = static_cast<float>(msg.angular.z);
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(omega)) {
        return;
    }

    const ChassisVelCmd cmd{
        .vx_m_s = std::clamp(vx, -kMaxChassisVelMS, kMaxChassisVelMS),
        .vy_m_s = std::clamp(vy, -kMaxChassisVelMS, kMaxChassisVelMS),
        .omega_rad_s = std::clamp(omega, -kMaxChassisOmegaRadS, kMaxChassisOmegaRadS),
    };
    hub_.publishChassisCmd(cmd, bsp::nowMs());
}

void MicroRosNode::heartbeatTimerThunk(rcl_timer_t* timer, int64_t last_call_time) {
    (void)last_call_time;
    if (timer != nullptr && g_active_node != nullptr) {
        g_active_node->onHeartbeatTimer();
    }
}

void MicroRosNode::cmdVelThunk(const void* msg_in, void* context) {
    if (msg_in == nullptr || context == nullptr) {
        return;
    }
    auto* self = static_cast<MicroRosNode*>(context);
    const auto* msg = static_cast<const geometry_msgs__msg__Twist*>(msg_in);
    self->onCmdVel(*msg);
}

} // namespace app

#else

namespace app {

MicroRosNode::MicroRosNode(bsp::UsbCdc& usb, DataHub& hub) noexcept
    : usb_(usb)
    , hub_(hub) {}

void MicroRosNode::step() noexcept {}

bool MicroRosNode::connected() const noexcept {
    return false;
}

} // namespace app

#endif