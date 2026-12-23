#include "app/chassis.hpp"

#include <algorithm>
#include <cmath>

namespace app {

ChassisController::ChassisController(const ChassisConfig& config, const WheelPidConfig& gain) noexcept
    : config_(config)
    , pid_{
          control::PidCalculator{gain.kp, gain.ki, gain.kd},
          control::PidCalculator{gain.kp, gain.ki, gain.kd},
          control::PidCalculator{gain.kp, gain.ki, gain.kd},
          control::PidCalculator{gain.kp, gain.ki, gain.kd},
      } {
    config_valid_ =
        (config_.type == ChassisType::Mecanum || config_.type == ChassisType::Omni4) &&
        std::isfinite(config_.wheel_radius_m) && config_.wheel_radius_m > 0.0f &&
        std::isfinite(config_.max_wheel_vel_rad_s) && config_.max_wheel_vel_rad_s > 0.0f &&
        std::isfinite(config_.half_wheel_base_m) && config_.half_wheel_base_m >= 0.0f &&
        std::isfinite(config_.half_wheel_track_m) && config_.half_wheel_track_m >= 0.0f;

    omni_rot_arm_m_ = std::hypot(config_.half_wheel_base_m, config_.half_wheel_track_m);

    for (auto& pid : pid_) {
        pid.output_min = -gain.max_torque_nm;
        pid.output_max = gain.max_torque_nm;
        pid.integral_min = -gain.integral_limit;
        pid.integral_max = gain.integral_limit;
    }
}

bool ChassisController::calculateTargets(const ChassisVelCmd& cmd,
                                         std::array<float, 4U>& targets) const noexcept {
    if (!config_valid_ ||
        !std::isfinite(cmd.vx_m_s) || !std::isfinite(cmd.vy_m_s) || !std::isfinite(cmd.omega_rad_s)) {
        return false;
    }

    const float r = config_.wheel_radius_m;
    const float vx = cmd.vx_m_s;
    const float vy = cmd.vy_m_s;

    if (config_.type == ChassisType::Mecanum) {
        const float rot = (config_.half_wheel_base_m + config_.half_wheel_track_m) * cmd.omega_rad_s;
        targets = {
            (vx - vy - rot) / r,
            (vx + vy + rot) / r,
            (vx - vy + rot) / r,
            (vx + vy - rot) / r,
        };
    } else {
        // X 型四轮全向轮（45° 布置，与麦轮保持一致的 0=FL,1=FR,2=RB,3=LB 符号约定）
        constexpr float kInvSqrt2 = 0.70710678f;
        const float rot = omni_rot_arm_m_ * cmd.omega_rad_s;
        targets = {
            ((vx - vy) * kInvSqrt2 - rot) / r,
            ((vx + vy) * kInvSqrt2 + rot) / r,
            ((vx - vy) * kInvSqrt2 + rot) / r,
            ((vx + vy) * kInvSqrt2 - rot) / r,
        };
    }

    float peak = 0.0f;
    for (const float speed : targets) {
        if (!std::isfinite(speed)) {
            return false;
        }
        peak = std::max(peak, std::abs(speed));
    }

    if (peak > config_.max_wheel_vel_rad_s) {
        const float scale = config_.max_wheel_vel_rad_s / peak;
        for (float& speed : targets) {
            speed *= scale;
        }
    }
    return true;
}

void ChassisController::process(uint32_t now_ms,
                                const ControlInputSnapshot& input,
                                Wheels& wheels) noexcept {
    const bool missed_period = has_updated_ && ((now_ms - last_update_ms_) > 2U);
    has_updated_ = true;
    last_update_ms_ = now_ms;

    std::array<float, 4U> targets{};
    const bool chassis_ok =
        input.chassis_valid &&
        bsp::sampleFresh(now_ms, input.chassis.timestamp_ms, config::kChassisCommandTimeoutMs) &&
        calculateTargets(input.chassis.value, targets);

    for (std::size_t i = 0U; i < wheels.size(); ++i) {
        auto& wheel = wheels[i];
        wheel.clearCommand();

        if (missed_period) {
            pid_[i].reset();
        }

        bsp::Sample<MotorState> feedback{};
        if (!wheel.readFreshFeedback(feedback, now_ms)) {
            pid_[i].reset();
            continue;
        }

        // 单轮直接力矩控制优先于底盘速度控制
        const auto& direct = input.motors[i];
        const bool direct_ok =
            input.motors_valid[i] &&
            bsp::sampleFresh(now_ms, direct.timestamp_ms, config::kMotorCommandTimeoutMs) &&
            direct.value.mode == MotorCommandMode::Torque &&
            DjiMotor::commandValid(direct.value);

        if (direct_ok) {
            pid_[i].reset();
            wheel.setCommand(direct.value, direct.timestamp_ms);
            continue;
        }

        if (!chassis_ok) {
            pid_[i].reset();
            continue;
        }

        const double error = static_cast<double>(targets[i]) - static_cast<double>(feedback.value.vel_rad_s);
        const double torque = pid_[i].update(error);
        if (!std::isfinite(torque)) {
            pid_[i].reset();
            continue;
        }

        wheel.setCommand(
            MotorCommand{
                .mode = MotorCommandMode::Torque,
                .torque_nm = static_cast<float>(torque),
            },
            now_ms);
    }
}

} // namespace app
