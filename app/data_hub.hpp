#pragma once

#include "bsp/latest_value.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace app {

// 整机电机索引（前 4 个固定为底盘轮序：左前、右前、右后、左后）
enum class MotorIndex : uint8_t {
    left_front = 0U,
    right_front = 1U,
    right_back = 2U,
    left_back = 3U,
    joint1 = 4U,
    joint2 = 5U,
    joint3 = 6U,
    count = 7U,
};

enum class LaserIndex : uint8_t {
    front = 0U,
    back  = 1U,
    left  = 2U,
    right = 3U,
    count = 4U,
};

inline constexpr std::size_t kChassisWheelCount = 4U;
inline constexpr std::size_t kMotorCount = static_cast<std::size_t>(MotorIndex::count);
inline constexpr std::size_t kLaserCount = static_cast<std::size_t>(LaserIndex::count);

constexpr std::size_t toIndex(MotorIndex index) noexcept {
    return static_cast<std::size_t>(index);
}

constexpr std::size_t toIndex(LaserIndex index) noexcept {
    return static_cast<std::size_t>(index);
}

enum class MotorCommandMode : uint8_t {
    Torque,
    Velocity,
    Position,
    PositionVelocity,
    Mit,
};

struct MotorCommand {
    MotorCommandMode mode{MotorCommandMode::Torque};
    float pos_rad{0.0f};
    float vel_rad_s{0.0f};
    float torque_nm{0.0f};
    float kp{0.0f};
    float kd{0.0f};
};

struct ChassisVelCmd {
    float vx_m_s{0.0f};
    float vy_m_s{0.0f};
    float omega_rad_s{0.0f};
};

struct MotorState {
    float pos_rad{0.0f};
    float vel_rad_s{0.0f};
    float torque_nm{0.0f};
    float temperature_c{0.0f};
    uint32_t fault_code{0U};
};

struct ImuState {
    float accel_m_s2[3]{};
    float gyro_rad_s[3]{};
};

struct LaserState {
    uint32_t distance_mm{0U};
    bool fault{false};
};

struct ControlInputSnapshot {
    bsp::Sample<ChassisVelCmd> chassis{};
    bool chassis_valid{false};

    std::array<bsp::Sample<MotorCommand>, kMotorCount> motors{};
    std::array<bool, kMotorCount> motors_valid{};
};

struct MotorTelemetrySnapshot {
    std::array<bsp::Sample<MotorState>, kMotorCount> motors{};
    std::array<bool, kMotorCount> valid{};
};

struct LaserTelemetrySnapshot {
    std::array<bsp::Sample<LaserState>, kLaserCount> lasers{};
    std::array<bool, kLaserCount> valid{};
    uint8_t active_count{0U}; // 本机实际配置的激光路数
};

// 跨任务数据中心（使用临界区整包快照）
class DataHub final {
public:
    DataHub() = default;
    DataHub(const DataHub&) = delete;
    DataHub& operator=(const DataHub&) = delete;

    // ================== 下行控制命令（ micro-ROS 订阅回调写入） ==================
    void publishChassisCmd(const ChassisVelCmd& cmd, uint32_t timestamp_ms) noexcept {
        taskENTER_CRITICAL();
        inputs_.chassis = bsp::Sample<ChassisVelCmd>{
            .value = cmd,
            .timestamp_ms = timestamp_ms,
            .sequence = ++chassis_seq_,
        };
        inputs_.chassis_valid = true;
        taskEXIT_CRITICAL();
    }

    bool publishMotorCmd(MotorIndex index, const MotorCommand& cmd, uint32_t timestamp_ms) noexcept {
        const std::size_t idx = toIndex(index);
        if (idx >= kMotorCount) {
            return false;
        }
        taskENTER_CRITICAL();
        inputs_.motors[idx] = bsp::Sample<MotorCommand>{
            .value = cmd,
            .timestamp_ms = timestamp_ms,
            .sequence = ++motor_seqs_[idx],
        };
        inputs_.motors_valid[idx] = true;
        taskEXIT_CRITICAL();
        return true;
    }

    // 一次临界区原子拷贝全部控制输入快照
    void snapshotInputs(ControlInputSnapshot& out) const noexcept {
        taskENTER_CRITICAL();
        out = inputs_;
        taskEXIT_CRITICAL();
    }

    // ================== 上行遥测状态（ micro-ROS 定时发布读取） ==================
    // 一次临界区原子发布全部电机遥测
    void publishMotorTelemetry(const MotorTelemetrySnapshot& snapshot) noexcept {
        motor_telemetry_.publish(snapshot);
    }

    bool snapshotMotors(MotorTelemetrySnapshot& out) const noexcept {
        return motor_telemetry_.read(out);
    }

    bool readMotorState(MotorIndex index, bsp::Sample<MotorState>& out) const noexcept {
        const std::size_t idx = toIndex(index);
        if (idx >= kMotorCount) {
            return false;
        }
        MotorTelemetrySnapshot snap{};
        if (!motor_telemetry_.read(snap) || !snap.valid[idx]) {
            return false;
        }
        out = snap.motors[idx];
        return true;
    }

    void publishImuState(const bsp::Sample<ImuState>& sample) noexcept {
        imu_state_.publish(sample);
    }
    
    bool readImuState(bsp::Sample<ImuState>& out) const noexcept {
        return imu_state_.read(out);
    }

    void publishLaserTelemetry(const LaserTelemetrySnapshot& snapshot) noexcept {
        laser_telemetry_.publish(snapshot);
    }

    bool snapshotLasers(LaserTelemetrySnapshot& out) const noexcept {
        return laser_telemetry_.read(out);
    }

private:
    ControlInputSnapshot inputs_{};
    uint32_t chassis_seq_{0U};
    std::array<uint32_t, kMotorCount> motor_seqs_{};

    bsp::LatestValue<MotorTelemetrySnapshot> motor_telemetry_{};
    bsp::LatestValue<LaserTelemetrySnapshot> laser_telemetry_{};
    bsp::LatestValue<bsp::Sample<ImuState>> imu_state_{};
};

} // namespace app
