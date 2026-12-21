#pragma once

#include "app/data_hub.hpp"
#include "bsp/can_bus.hpp"
#include "devices/motors/dji_motor.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace app {

// 电机工程适配节点：把 0 耦合的裸电机驱动接入 bsp::CanBus 与超时/故障安全保护
template<typename Driver>
class MotorNode final {
public:
    using Config = typename Driver::Config;

    explicit MotorNode(const Config& config) noexcept
        : driver_(config) {}

    MotorNode(const MotorNode&) = delete;
    MotorNode& operator=(const MotorNode&) = delete;

    Driver& driver() noexcept { return driver_; }
    const Driver& driver() const noexcept { return driver_; }

    // 直接供 CanBus::subscribe<&MotorNode::onCanFrame>(...) 绑定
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

private:
    Driver driver_;
    MotorCommand cmd_{};
    uint32_t cmd_timestamp_ms_{0U};
    bool cmd_valid_{false};
    uint32_t command_timeout_ms_{100U};
    uint32_t feedback_timeout_ms_{100U};
};

// DJI 四电机同帧组包发送器
class DjiGroupTx final {
public:
    using DjiNode = MotorNode<device::DjiMotor>;

    DjiGroupTx(bsp::CanBus& bus,
               device::DjiMotor::CommandGroup group,
               std::array<const DjiNode*, 4U> motors) noexcept
        : bus_(bus)
        , group_(group)
        , motors_(motors) {}

    bool process(uint32_t now_ms) noexcept {
        std::array<int16_t, 4U> raw{};
        for (std::size_t i = 0U; i < motors_.size(); ++i) {
            if (motors_[i] == nullptr) {
                continue;
            }
            const auto cmd = motors_[i]->safeOutput(MotorCommandMode::Torque, now_ms);
            raw[i] = motors_[i]->driver().encodeTorque(cmd.torque_nm);
        }
        const auto frame = device::DjiMotor::packCommandFrame(group_, raw);
        return bus_.send(frame.id, frame.extended, frame.data.data(), frame.length);
    }

    bool sendZero() noexcept {
        const auto frame = device::DjiMotor::packCommandFrame(group_, {0, 0, 0, 0});
        return bus_.send(frame.id, frame.extended, frame.data.data(), frame.length);
    }

private:
    bsp::CanBus& bus_;
    device::DjiMotor::CommandGroup group_;
    std::array<const DjiNode*, 4U> motors_{};
};

// MIT 运控电机（DM / RobStride）使能与周期发送状态机
template<typename Driver>
class MitMotorTx final {
public:
    MitMotorTx(bsp::CanBus& bus, MotorNode<Driver>& motor) noexcept
        : bus_(bus)
        , motor_(motor) {}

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

    bool process(uint32_t now_ms) noexcept {
        switch (state_) {
        case State::Disabled:
            return true;
        case State::StopPending:
            if constexpr (requires(Driver& d) { d.makeSetMitModeFrame(); }) {
                if (!sendDriverFrame(motor_.driver().makeDisableFrame())) {
                    return false;
                }
                state_ = State::ModePending;
            } else {
                state_ = State::EnablePending;
            }
            return true;
        case State::ModePending:
            if constexpr (requires(Driver& d) { d.makeSetMitModeFrame(); }) {
                if (!sendDriverFrame(motor_.driver().makeSetMitModeFrame())) {
                    return false;
                }
            }
            state_ = State::EnablePending;
            return true;
        case State::EnablePending:
            if (!sendDriverFrame(motor_.driver().makeEnableFrame())) {
                return false;
            }
            state_ = State::Active;
            return true;
        case State::DisablePending:
            if (!sendDriverFrame(motor_.driver().makeDisableFrame())) {
                return false;
            }
            state_ = State::Disabled;
            return true;
        case State::Active:
            return sendMit(motor_.safeOutput(MotorCommandMode::Mit, now_ms));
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
        return sendDriverFrame(motor_.driver().makeMitControlFrame(
            cmd.pos_rad, cmd.vel_rad_s, cmd.kp, cmd.kd, cmd.torque_nm));
    }

    bsp::CanBus& bus_;
    MotorNode<Driver>& motor_;
    State state_{State::Disabled};
};

} // namespace app
