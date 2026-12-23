#pragma once

#include "app/data_hub.hpp"
#include "app/robot_config.hpp"
#include "bsp/can_bus.hpp"
#include "devices/motors/dji_motor.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace app {

// 电机适配基类：将 0 耦合裸电机驱动接入 CAN 回调、命令缓存与超时/故障安全门控（无虚函数开销）
template<typename Driver>
class MotorBase {
public:
    using Config = typename Driver::Config;

    explicit MotorBase(const Config& config) noexcept
        : driver_(config) {}

    MotorBase(const MotorBase&) = delete;
    MotorBase& operator=(const MotorBase&) = delete;

    Driver& driver() noexcept { return driver_; }
    const Driver& driver() const noexcept { return driver_; }

    // 直接供 CanBus::subscribe<&MotorBase::onCanFrame>(...) 绑定
    void onCanFrame(const bsp::CanFrame& frame) noexcept {
        if constexpr (requires { driver_.parseFeedback(frame.id, frame.data.data(), frame.length, frame.timestamp_ms); }) {
            (void)driver_.parseFeedback(frame.id, frame.data.data(), frame.length, frame.timestamp_ms);
        } else {
            (void)driver_.parseFeedback(frame.data.data(), frame.length, frame.timestamp_ms);
        }
    }

    void clearCommand() noexcept {
        cmd_valid_ = false;
    }

    void setCommand(const MotorCommand& cmd, uint32_t timestamp_ms) noexcept {
        cmd_ = cmd;
        cmd_timestamp_ms_ = timestamp_ms;
        cmd_valid_ = true;
    }

    static bool commandValid(const MotorCommand& cmd) noexcept {
        return std::isfinite(cmd.pos_rad) &&
               std::isfinite(cmd.vel_rad_s) &&
               std::isfinite(cmd.torque_nm) &&
               std::isfinite(cmd.kp) &&
               std::isfinite(cmd.kd) &&
               cmd.kp >= 0.0f &&
               cmd.kd >= 0.0f;
    }

    bool readStateSample(bsp::Sample<MotorState>& out) const noexcept {
        const auto& fb = driver_.feedback();
        if (!fb.valid) {
            return false;
        }
        out.value = MotorState{
            .pos_rad = fb.pos_rad,
            .vel_rad_s = fb.vel_rad_s,
            .torque_nm = fb.torque_nm,
            .temperature_c = fb.temperature_c,
            .fault_code = fb.fault_code,
        };
        out.timestamp_ms = fb.timestamp_ms;
        out.sequence = fb.sequence;
        return true;
    }

    bool readFreshFeedback(bsp::Sample<MotorState>& out, uint32_t now_ms) const noexcept {
        if (!readStateSample(out)) {
            return false;
        }
        return bsp::sampleFresh(now_ms, out.timestamp_ms, feedback_timeout_ms_) &&
               out.value.fault_code == 0U &&
               std::isfinite(out.value.pos_rad) &&
               std::isfinite(out.value.vel_rad_s) &&
               std::isfinite(out.value.torque_nm);
    }

    MotorCommand safeOutput(MotorCommandMode expected_mode, uint32_t now_ms) const noexcept {
        const MotorCommand zero{.mode = expected_mode};
        if (!cmd_valid_ ||
            cmd_.mode != expected_mode ||
            !commandValid(cmd_) ||
            !bsp::sampleFresh(now_ms, cmd_timestamp_ms_, command_timeout_ms_)) {
            return zero;
        }

        bsp::Sample<MotorState> fb{};
        if (!readFreshFeedback(fb, now_ms)) {
            return zero;
        }
        return cmd_;
    }

protected:
    ~MotorBase() = default;

private:
    Driver driver_;
    MotorCommand cmd_{};
    uint32_t cmd_timestamp_ms_{0U};
    bool cmd_valid_{false};
    uint32_t command_timeout_ms_{config::kMotorCommandTimeoutMs};
    uint32_t feedback_timeout_ms_{config::kMotorFeedbackTimeoutMs};
};

// DJI 电机直接使用基础适配（四电机共用一帧 CAN，通过 sendDjiGroup 组包发送）
class DjiMotor final : public MotorBase<device::DjiMotor> {
public:
    using MotorBase<device::DjiMotor>::MotorBase;

    bool bindCan(bsp::CanBus& bus, uint32_t rx_id) noexcept {
        return bus.subscribe<&DjiMotor::onCanFrame>(rx_id, *this);
    }
};

inline bool sendDjiGroup(bsp::CanBus& bus,
                         device::DjiMotor::CommandGroup group,
                         const std::array<const DjiMotor*, 4U>& motors,
                         uint32_t now_ms) noexcept {
    std::array<int16_t, 4U> raw{};
    for (std::size_t i = 0U; i < motors.size(); ++i) {
        if (motors[i] == nullptr) {
            continue;
        }
        const auto cmd = motors[i]->safeOutput(MotorCommandMode::Torque, now_ms);
        raw[i] = motors[i]->driver().encodeTorque(cmd.torque_nm);
    }
    const auto frame = device::DjiMotor::packCommandFrame(group, raw);
    return bus.send(frame.id, frame.extended, frame.data.data(), frame.length);
}

inline bool sendDjiGroup(bsp::CanBus& bus,
                         device::DjiMotor::CommandGroup group,
                         const std::array<DjiMotor, 4U>& motors,
                         uint32_t now_ms) noexcept {
    return sendDjiGroup(bus, group, {&motors[0], &motors[1], &motors[2], &motors[3]}, now_ms);
}

// 单帧独立的 MIT 运控电机（DM / RobStride）：继承 MotorBase，扩展 CAN 发送与使能状态机
template<typename Driver>
class MitMotor final : public MotorBase<Driver> {
public:
    using Base = MotorBase<Driver>;
    using Config = typename Driver::Config;

    MitMotor(bsp::CanBus& bus, const Config& config) noexcept
        : Base(config)
        , bus_(bus) {}

    // 显式指定标准/扩展反馈 ID 绑定 CAN 回调（如 DM4310: 0x11）
    bool bindCan(uint32_t rx_id, bool extended = false, uint32_t mask = 0xFFFFFFFFU) noexcept {
        return bus_.subscribe<&MitMotor::onCanFrame>(rx_id, *this, extended, mask);
    }

    // 带内置扩展帧路由的电机（如 RobStride RS01/RS05）可直接无参绑定
    bool bindCan() noexcept requires requires(const Driver& d) {
        d.receiveRouteId();
        Driver::receiveRouteMask();
    } {
        return bus_.subscribe<&MitMotor::onCanFrame>(
            this->driver().receiveRouteId(),
            *this,
            true,
            Driver::receiveRouteMask());
    }

    // 发一帧零 MIT 命令并启动使能状态机（RS 电机按 Stop -> MIT 模式 -> Enable 顺序）
    void arm() noexcept {
        (void)sendZero();
        requestEnable();
    }

    void requestEnable() noexcept {
        if constexpr (requires(Driver& d) { d.makeSetMitModeFrame(); }) {
            state_ = State::StopPending;
        } else {
            state_ = State::EnablePending;
        }
    }

    void requestDisable() noexcept {
        state_ = State::DisablePending;
    }

    bool transmit(uint32_t now_ms) noexcept {
        switch (state_) {
        case State::Disabled:
            return true;
        case State::StopPending:
            if constexpr (requires(Driver& d) { d.makeSetMitModeFrame(); }) {
                if (!sendDriverFrame(this->driver().makeDisableFrame())) {
                    return false;
                }
                state_ = State::ModePending;
            } else {
                state_ = State::EnablePending;
            }
            return true;
        case State::ModePending:
            if constexpr (requires(Driver& d) { d.makeSetMitModeFrame(); }) {
                if (!sendDriverFrame(this->driver().makeSetMitModeFrame())) {
                    return false;
                }
            }
            state_ = State::EnablePending;
            return true;
        case State::EnablePending:
            if (!sendDriverFrame(this->driver().makeEnableFrame())) {
                return false;
            }
            state_ = State::Active;
            return true;
        case State::DisablePending:
            if (!sendDriverFrame(this->driver().makeDisableFrame())) {
                return false;
            }
            state_ = State::Disabled;
            return true;
        case State::Active:
            return sendMit(this->safeOutput(MotorCommandMode::Mit, now_ms));
        }
        return false;
    }

    bool sendZero() noexcept {
        return sendMit(MotorCommand{.mode = MotorCommandMode::Mit});
    }

private:
    enum class State : uint8_t {
        Disabled,
        StopPending,
        ModePending,
        EnablePending,
        Active,
        DisablePending,
    };

    template<typename DriverFrame>
    bool sendDriverFrame(const DriverFrame& f) noexcept {
        return bus_.send(f.id, f.extended, f.data.data(), f.length);
    }

    bool sendMit(const MotorCommand& cmd) noexcept {
        return sendDriverFrame(this->driver().makeMitControlFrame(
            cmd.pos_rad, cmd.vel_rad_s, cmd.kp, cmd.kd, cmd.torque_nm));
    }

    bsp::CanBus& bus_;
    State state_{State::Disabled};
};

} // namespace app
