#include "app/microros_node.hpp"

#if defined(APP_ENABLE_MICROROS)

#include "app/microros_port.hpp"
#include "app/robot_config.hpp"
#include "bsp/log.hpp"
#include "bsp/timebase.hpp"

#include <rmw_microros/rmw_microros.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace app {

namespace {

constexpr uint32_t kWaitUsbDelayMs = 100U;
constexpr uint32_t kRetryPingDelayMs = 200U;
constexpr int kPingTimeoutMs = 100;
constexpr int kTimeSyncTimeoutMs = 1000;
constexpr uint32_t kMaxConsecutiveTxErrors = 20U;
constexpr TickType_t kMaxCatchUpTicks = pdMS_TO_TICKS(10U);

// 底盘与机械臂安全限幅
constexpr float kMaxChassisVelMS = 1.5f;
constexpr float kMaxChassisOmegaRadS = 3.0f;
constexpr float kMaxGm6020TorqueNm = 1.5f;
constexpr float kMaxMitPosRad = 12.5f;
constexpr float kMaxMitVelRadS = 10.0f;
constexpr float kMaxMitKp = 80.0f;
constexpr float kMaxMitKd = 5.0f;
constexpr float kMaxMitTorqueNm = 5.0f;

constexpr uint8_t kJointMaskJ1 = 1U << 0U;
constexpr uint8_t kJointMaskJ2 = 1U << 1U;
constexpr uint8_t kJointMaskJ3 = 1U << 2U;

inline bool allFinite(float a, float b, float c, float d, float e) noexcept {
    return std::isfinite(a) && std::isfinite(b) && std::isfinite(c) &&
           std::isfinite(d) && std::isfinite(e);
}

} // namespace

MicroRosNode::MicroRosNode(bsp::UsbCdc& usb,
                           DataHub& hub,
                           PowerCallback power_cb,
                           void* power_ctx) noexcept
    : usb_(usb)
    , hub_(hub)
    , power_cb_(power_cb)
    , power_ctx_(power_ctx) {}

bool MicroRosNode::connected() const noexcept {
    return connected_.load(std::memory_order_acquire);
}

void MicroRosNode::step() noexcept {
    if (!port_initialized_) {
        if (!microros_port::init(usb_)) {
            LOG_ERROR("micro-ROS port init failed");
            vTaskDelay(pdMS_TO_TICKS(500U));
            return;
        }
        port_initialized_ = true;
    }

    switch (state_) {
        case State::WaitingAgent: {
            if (!usb_.hostReady()) {
                vTaskDelay(pdMS_TO_TICKS(kWaitUsbDelayMs));
                return;
            }
            if (rmw_uros_ping_agent(kPingTimeoutMs, 1U) == RMW_RET_OK) {
                state_ = State::AgentAvailable;
            } else {
                vTaskDelay(pdMS_TO_TICKS(kRetryPingDelayMs));
            }
            break;
        }

        case State::AgentAvailable: {
            if (createEntities()) {
                connected_.store(true, std::memory_order_release);
                last_loop_wake_ = xTaskGetTickCount();
                consecutive_tx_errors_ = 0U;
                has_last_imu_seq_ = false;
                has_last_laser_seq_.fill(false);
                last_laser_seqs_.fill(0U);
                prev_laser_online_mask_ = 0U;
                state_ = State::AgentConnected;
                LOG_INFO("micro-ROS connected (time_sync=%u)",
                         rmw_uros_epoch_synchronized() ? 1U : 0U);
            } else {
                LOG_WARN("micro-ROS entity creation failed, retrying");
                destroyEntities();
                vTaskDelay(pdMS_TO_TICKS(kRetryPingDelayMs));
                state_ = State::WaitingAgent;
            }
            break;
        }

        case State::AgentConnected: {
            if (!usb_.hostReady()) {
                state_ = State::AgentDisconnected;
                break;
            }

            // 1. 0 超时非阻塞排空收到的 /cmd_vel、/arm_cmd、/arm_enable
            rclc_executor_spin_some(&executor_, 0ULL);

            // 2. 发布遥测：电机 1000 Hz / IMU 200 Hz / 多路激光 400 Hz
            publishTelemetry(bsp::nowMs());

            if (consecutive_tx_errors_ >= kMaxConsecutiveTxErrors) {
                state_ = State::AgentDisconnected;
                break;
            }

            // 3. 1 ms (1000 Hz) 绝对节拍；落后过多时重对齐防止突发补发
            const TickType_t now_tick = xTaskGetTickCount();
            if ((now_tick - last_loop_wake_) > kMaxCatchUpTicks) {
                last_loop_wake_ = now_tick;
            }
            vTaskDelayUntil(&last_loop_wake_, pdMS_TO_TICKS(1U));
            break;
        }

        case State::AgentDisconnected: {
            connected_.store(false, std::memory_order_release);
            zeroAllCommands(bsp::nowMs());
            destroyEntities();

            const auto mem = microros_port::allocatorStats();
            LOG_WARN("micro-ROS disconnected (heap cur=%lu peak=%lu fail=%lu)",
                     static_cast<unsigned long>(mem.current_bytes),
                     static_cast<unsigned long>(mem.peak_bytes),
                     static_cast<unsigned long>(mem.failed_count));

            state_ = State::WaitingAgent;
            vTaskDelay(pdMS_TO_TICKS(kRetryPingDelayMs));
            break;
        }
    }
}

bool MicroRosNode::createEntities() noexcept {
    allocator_ = rcl_get_default_allocator();
    support_ = rclc_support_t{};
    node_ = rcl_get_zero_initialized_node();
    motor_state_pub_ = rcl_get_zero_initialized_publisher();
    imu_pub_ = rcl_get_zero_initialized_publisher();
    laser_pub_ = rcl_get_zero_initialized_publisher();
    cmd_vel_sub_ = rcl_get_zero_initialized_subscription();
    arm_cmd_sub_ = rcl_get_zero_initialized_subscription();
    arm_enable_srv_ = rcl_get_zero_initialized_service();
    executor_ = rclc_executor_get_zero_initialized_executor();

    motor_state_msg_ = {};
    imu_msg_ = {};
    laser_msg_ = {};
    cmd_vel_msg_ = {};
    arm_cmd_msg_ = {};
    arm_enable_req_ = {};
    arm_enable_resp_ = {};

    // 在 micro-ROS 的 C 接口里，字符串不是 std::string，也没有自带内存，而是只有 3 个字段的描述符:data size capacity
    // 绑定静态字符串缓冲
    imu_msg_.header.frame_id.data = imu_frame_id_;
    imu_msg_.header.frame_id.size = std::strlen(imu_frame_id_);
    imu_msg_.header.frame_id.capacity = sizeof(imu_frame_id_);
    
    imu_msg_.orientation_covariance[0] = -1.0;

    arm_resp_msg_[0] = '\0';
    arm_enable_resp_.message.data = arm_resp_msg_;
    arm_enable_resp_.message.size = 0U;
    arm_enable_resp_.message.capacity = sizeof(arm_resp_msg_);

    if (rclc_support_init(&support_, 0, nullptr, &allocator_) != RCL_RET_OK) {
        return false;
    }
    support_ok_ = true;

    if (rclc_node_init_default(&node_, "h7_robot", "", &support_) != RCL_RET_OK) {
        return false;
    }
    node_ok_ = true;

    // 高频上行发布者采用 BEST_EFFORT(不需要PC端应答)
    if (rclc_publisher_init_best_effort(
            &motor_state_pub_,
            &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(h7_interfaces, msg, MotorState),
            "motor_state") != RCL_RET_OK) {
        return false;
    }
    motor_state_pub_ok_ = true;

    if (rclc_publisher_init_best_effort(
            &imu_pub_,
            &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
            "imu/data_raw") != RCL_RET_OK) {
        return false;
    }
    imu_pub_ok_ = true;

    if (rclc_publisher_init_best_effort(
            &laser_pub_,
            &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(h7_interfaces, msg, LaserRange),
            "laser_range") != RCL_RET_OK) {
        return false;
    }
    laser_pub_ok_ = true;

    // 下行控制订阅 + 使能服务
    if (rclc_subscription_init_default(
            &cmd_vel_sub_,
            &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "cmd_vel") != RCL_RET_OK) {
        return false;
    }
    cmd_vel_sub_ok_ = true;

    if (rclc_subscription_init_default(
            &arm_cmd_sub_,
            &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(h7_interfaces, msg, ArmCommand),
            "arm_cmd") != RCL_RET_OK) {
        return false;
    }
    arm_cmd_sub_ok_ = true;

    if (rclc_service_init_default(
            &arm_enable_srv_,
            &node_,
            ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool),
            "arm_enable") != RCL_RET_OK) {
        return false;
    }
    arm_enable_srv_ok_ = true;

    // 句柄总数 = 2 个订阅 + 1 个服务 = 3
    if (rclc_executor_init(&executor_, &support_.context, 3U, &allocator_) != RCL_RET_OK) {
        return false;
    }
    executor_ok_ = true;

    if (rclc_executor_add_subscription_with_context(
            &executor_,
            &cmd_vel_sub_,
            &cmd_vel_msg_,
            &MicroRosNode::cmdVelThunk,
            this,
            ON_NEW_DATA) != RCL_RET_OK) {
        return false;
    }

    if (rclc_executor_add_subscription_with_context(
            &executor_,
            &arm_cmd_sub_,
            &arm_cmd_msg_,
            &MicroRosNode::armCmdThunk,
            this,
            ON_NEW_DATA) != RCL_RET_OK) {
        return false;
    }

    if (rclc_executor_add_service_with_context(
            &executor_,
            &arm_enable_srv_,
            &arm_enable_req_,
            &arm_enable_resp_,
            &MicroRosNode::armEnableThunk,
            this) != RCL_RET_OK) {
        return false;
    }

    (void)rmw_uros_sync_session(kTimeSyncTimeoutMs);
    return true;
}

void MicroRosNode::destroyEntities() noexcept {
    if (executor_ok_) {
        rclc_executor_fini(&executor_);
        executor_ok_ = false;
    }
    if (arm_enable_srv_ok_) {
        rcl_service_fini(&arm_enable_srv_, &node_);
        arm_enable_srv_ok_ = false;
    }
    if (arm_cmd_sub_ok_) {
        rcl_subscription_fini(&arm_cmd_sub_, &node_);
        arm_cmd_sub_ok_ = false;
    }
    if (cmd_vel_sub_ok_) {
        rcl_subscription_fini(&cmd_vel_sub_, &node_);
        cmd_vel_sub_ok_ = false;
    }
    if (laser_pub_ok_) {
        rcl_publisher_fini(&laser_pub_, &node_);
        laser_pub_ok_ = false;
    }
    if (imu_pub_ok_) {
        rcl_publisher_fini(&imu_pub_, &node_);
        imu_pub_ok_ = false;
    }
    if (motor_state_pub_ok_) {
        rcl_publisher_fini(&motor_state_pub_, &node_);
        motor_state_pub_ok_ = false;
    }
    if (node_ok_) {
        rcl_node_fini(&node_);
        node_ok_ = false;
    }
    if (support_ok_) {
        rclc_support_fini(&support_);
        support_ok_ = false;
    }
}

void MicroRosNode::publishTelemetry(uint32_t now_ms) noexcept {
    publishMotorState(now_ms);
    publishImuIfUpdated(now_ms);
    publishLaserIfUpdated(now_ms);
}

void MicroRosNode::publishMotorState(uint32_t now_ms) noexcept {
    motor_state_msg_.stamp_ms = now_ms;
    motor_state_msg_.online_mask = 0U;
    motor_state_msg_.fault_mask = 0U;

    MotorTelemetrySnapshot snap{};
    const bool has_snap = hub_.snapshotMotors(snap);
    for (std::size_t i = 0U; i < kMotorCount; ++i) {
        if (has_snap && snap.valid[i] &&
            bsp::sampleFresh(now_ms, snap.motors[i].timestamp_ms, config::kMotorFeedbackTimeoutMs)) {
            const auto& m = snap.motors[i].value;
            motor_state_msg_.online_mask |= static_cast<uint8_t>(1U << i);
            if (m.fault_code != 0U) {
                motor_state_msg_.fault_mask |= static_cast<uint8_t>(1U << i);
            }
            motor_state_msg_.pos[i] = m.pos_rad;
            motor_state_msg_.vel[i] = m.vel_rad_s;
            motor_state_msg_.torque[i] = m.torque_nm;
        } else {
            motor_state_msg_.pos[i] = 0.0f;
            motor_state_msg_.vel[i] = 0.0f;
            motor_state_msg_.torque[i] = 0.0f;
        }
    }

    if (rcl_publish(&motor_state_pub_, &motor_state_msg_, nullptr) == RCL_RET_OK) {
        consecutive_tx_errors_ = 0U;
    } else {
        ++consecutive_tx_errors_;
    }
}

void MicroRosNode::publishImuIfUpdated(uint32_t now_ms) noexcept {
    bsp::Sample<ImuState> imu_snap{};
    if (!hub_.readImuState(imu_snap) ||
        !bsp::sampleFresh(now_ms, imu_snap.timestamp_ms, config::kBmi088OfflineTimeoutMs)) {
        return;
    }
    if (has_last_imu_seq_ && imu_snap.sequence == last_imu_seq_) {
        return;
    }
    has_last_imu_seq_ = true;
    last_imu_seq_ = imu_snap.sequence;

    if (rmw_uros_epoch_synchronized()) {
        const int64_t ns = rmw_uros_epoch_nanos();
        imu_msg_.header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
        imu_msg_.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    } else {
        imu_msg_.header.stamp.sec = static_cast<int32_t>(now_ms / 1000U);
        imu_msg_.header.stamp.nanosec = (now_ms % 1000U) * 1000000U;
    }

    imu_msg_.linear_acceleration.x = static_cast<double>(imu_snap.value.accel_m_s2[0]);
    imu_msg_.linear_acceleration.y = static_cast<double>(imu_snap.value.accel_m_s2[1]);
    imu_msg_.linear_acceleration.z = static_cast<double>(imu_snap.value.accel_m_s2[2]);

    imu_msg_.angular_velocity.x = static_cast<double>(imu_snap.value.gyro_rad_s[0]);
    imu_msg_.angular_velocity.y = static_cast<double>(imu_snap.value.gyro_rad_s[1]);
    imu_msg_.angular_velocity.z = static_cast<double>(imu_snap.value.gyro_rad_s[2]);

    if (rcl_publish(&imu_pub_, &imu_msg_, nullptr) != RCL_RET_OK) {
        ++consecutive_tx_errors_;
    }
}

void MicroRosNode::publishLaserIfUpdated(uint32_t now_ms) noexcept {
    LaserTelemetrySnapshot snap{};
    if (!hub_.snapshotLasers(snap)) {
        return;
    }

    uint8_t online_mask = 0U;
    uint8_t updated_mask = 0U;
    uint8_t fault_mask = 0U;

    laser_msg_ = {};
    laser_msg_.stamp_ms = now_ms;

    for (std::size_t i = 0U; i < kLaserCount; ++i) {
        if (!snap.valid[i]) {
            continue;
        }
        const auto& sample = snap.lasers[i];
        if (!bsp::sampleFresh(now_ms, sample.timestamp_ms, config::kLaserOfflineTimeoutMs)) {
            continue;
        }

        const uint8_t bit = static_cast<uint8_t>(1U << i);
        online_mask |= bit;

        if (!has_last_laser_seq_[i] || sample.sequence != last_laser_seqs_[i]) {
            has_last_laser_seq_[i] = true;
            last_laser_seqs_[i] = sample.sequence;
            updated_mask |= bit;
        }

        if (sample.value.fault) {
            fault_mask |= bit;
        } else {
            laser_msg_.distance_mm[i] = sample.value.distance_mm;
        }
    }

    // 任意一路收到新数据，或有激光刚掉线/刚上线，立刻发一帧
    const bool online_changed = (online_mask != prev_laser_online_mask_);
    if (updated_mask == 0U && !online_changed) {
        return;
    }

    prev_laser_online_mask_ = online_mask;
    laser_msg_.online_mask = online_mask;
    laser_msg_.updated_mask = updated_mask;
    laser_msg_.fault_mask = fault_mask;
    laser_msg_.active_count = snap.active_count;

    if (rcl_publish(&laser_pub_, &laser_msg_, nullptr) != RCL_RET_OK) {
        ++consecutive_tx_errors_;
    }
}

void MicroRosNode::zeroAllCommands(uint32_t now_ms) noexcept {
    hub_.publishChassisCmd(ChassisVelCmd{}, now_ms);
    hub_.publishMotorCmd(MotorIndex::joint1, MotorCommand{.mode = MotorCommandMode::Torque}, now_ms);
    hub_.publishMotorCmd(MotorIndex::joint2, MotorCommand{.mode = MotorCommandMode::Mit}, now_ms);
    hub_.publishMotorCmd(MotorIndex::joint3, MotorCommand{.mode = MotorCommandMode::Mit}, now_ms);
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

void MicroRosNode::onArmCmd(const h7_interfaces__msg__ArmCommand& msg) noexcept {
    const uint32_t now_ms = bsp::nowMs();

    const auto publish_torque = [&](uint8_t mask, MotorIndex idx, float torque) {
        if ((msg.joint_mask & mask) == 0U || !std::isfinite(torque)) {
            return;
        }
        const MotorCommand cmd{
            .mode = MotorCommandMode::Torque,
            .torque_nm = std::clamp(torque, -kMaxGm6020TorqueNm, kMaxGm6020TorqueNm),
        };
        hub_.publishMotorCmd(idx, cmd, now_ms);
    };

    const auto publish_mit = [&](uint8_t mask, MotorIndex idx,
                                 float pos, float vel, float kp, float kd, float torque) {
        if ((msg.joint_mask & mask) == 0U || !allFinite(pos, vel, kp, kd, torque)) {
            return;
        }
        const MotorCommand cmd{
            .mode = MotorCommandMode::Mit,
            .pos_rad = std::clamp(pos, -kMaxMitPosRad, kMaxMitPosRad),
            .vel_rad_s = std::clamp(vel, -kMaxMitVelRadS, kMaxMitVelRadS),
            .torque_nm = std::clamp(torque, -kMaxMitTorqueNm, kMaxMitTorqueNm),
            .kp = std::clamp(kp, 0.0f, kMaxMitKp),
            .kd = std::clamp(kd, 0.0f, kMaxMitKd),
        };
        hub_.publishMotorCmd(idx, cmd, now_ms);
    };

    publish_torque(kJointMaskJ1, MotorIndex::joint1, msg.j1_torque);
    publish_mit(kJointMaskJ2, MotorIndex::joint2, msg.j2_pos, msg.j2_vel, msg.j2_kp, msg.j2_kd, msg.j2_torque);
    publish_mit(kJointMaskJ3, MotorIndex::joint3, msg.j3_pos, msg.j3_vel, msg.j3_kp, msg.j3_kd, msg.j3_torque);
}

void MicroRosNode::onArmEnable(const std_srvs__srv__SetBool_Request& req,
                               std_srvs__srv__SetBool_Response& resp) noexcept {
    if (power_cb_ == nullptr) {
        resp.success = false;
        const char* text = "power callback missing";
        std::strncpy(arm_resp_msg_, text, sizeof(arm_resp_msg_) - 1U);
        arm_resp_msg_[sizeof(arm_resp_msg_) - 1U] = '\0';
        resp.message.data = arm_resp_msg_;
        resp.message.size = std::strlen(arm_resp_msg_);
        resp.message.capacity = sizeof(arm_resp_msg_);
        return;
    }

    if (req.data) {
        power_cb_(power_ctx_, ArmPowerAction::Arm);
        LOG_INFO("micro-ROS service: arm requested");
    } else {
        const uint32_t now_ms = bsp::nowMs();
        (void)hub_.publishMotorCmd(MotorIndex::joint1, MotorCommand{.mode = MotorCommandMode::Torque}, now_ms);
        (void)hub_.publishMotorCmd(MotorIndex::joint2, MotorCommand{.mode = MotorCommandMode::Mit}, now_ms);
        (void)hub_.publishMotorCmd(MotorIndex::joint3, MotorCommand{.mode = MotorCommandMode::Mit}, now_ms);
        power_cb_(power_ctx_, ArmPowerAction::Disarm);
        LOG_INFO("micro-ROS service: disarm requested");
    }

    const char* text = req.data ? "arm requested" : "disarm requested";
    std::strncpy(arm_resp_msg_, text, sizeof(arm_resp_msg_) - 1U);
    arm_resp_msg_[sizeof(arm_resp_msg_) - 1U] = '\0';
    resp.success = true;
    resp.message.data = arm_resp_msg_;
    resp.message.size = std::strlen(arm_resp_msg_);
    resp.message.capacity = sizeof(arm_resp_msg_);
}

void MicroRosNode::cmdVelThunk(const void* msg_in, void* context) {
    if (msg_in == nullptr || context == nullptr) {
        return;
    }
    auto* self = static_cast<MicroRosNode*>(context);
    self->onCmdVel(*static_cast<const geometry_msgs__msg__Twist*>(msg_in));
}

void MicroRosNode::armCmdThunk(const void* msg_in, void* context) {
    if (msg_in == nullptr || context == nullptr) {
        return;
    }
    auto* self = static_cast<MicroRosNode*>(context);
    self->onArmCmd(*static_cast<const h7_interfaces__msg__ArmCommand*>(msg_in));
}

void MicroRosNode::armEnableThunk(const void* req_in, void* resp_out, void* context) {
    if (req_in == nullptr || resp_out == nullptr || context == nullptr) {
        return;
    }
    auto* self = static_cast<MicroRosNode*>(context);
    self->onArmEnable(*static_cast<const std_srvs__srv__SetBool_Request*>(req_in),
                      *static_cast<std_srvs__srv__SetBool_Response*>(resp_out));
}

} // namespace app

#else

namespace app {

MicroRosNode::MicroRosNode(bsp::UsbCdc& usb,
                           DataHub& hub,
                           PowerCallback power_cb,
                           void* power_ctx) noexcept
    : usb_(usb)
    , hub_(hub)
    , power_cb_(power_cb)
    , power_ctx_(power_ctx) {}

void MicroRosNode::step() noexcept {}

bool MicroRosNode::connected() const noexcept {
    return false;
}

} // namespace app

#endif