#pragma once

#include "components/messaging/sample.hpp"
#include "devices/motors/motor_command.hpp"
#include "devices/motors/motor_state.hpp"
#include <cmath>
#include <cstdint>

namespace robot::motor{
    using device::MotorState;
    template<typename Driver>
    class Motor final{
    public:
        using Config = typename Driver::Config;
        explicit Motor(const Config& config) noexcept
            : driver_(config) {}
        Motor(const Motor&) = delete;
        Motor& operator=(const Motor&) = delete;

        Driver& driver() noexcept { return driver_; }
        const Driver& driver() const noexcept { return driver_; }
        void clearCommand() noexcept{ valid_ = false;}
        void setCommand(const device::MotorCommand& command, std::uint32_t timestamp_ms) noexcept{
            command_ = command;
            timestamp_ms_ = timestamp_ms;
            valid_ = true;
        }
        static bool commandValid(const device::MotorCommand& command) noexcept {
            return std::isfinite(command.pos_rad) &&
                std::isfinite(command.vel_rad_s) &&
                std::isfinite(command.torque_nm) &&
                std::isfinite(command.kp) &&
                std::isfinite(command.kd) &&
                command.kp >= 0.0f &&
                command.kd >= 0.0f;
        }
        // 控制使用，检查超时和故障
        bool readFeedback(messaging::Sample<MotorState>& sample, std::uint32_t now_ms) const noexcept{
            if(!driver_.readState(sample)){
                return false;
            }
            return messaging::sampleFresh(
                   now_ms,
                   sample.timestamp_ms,
                   feedback_timeout_ms_) &&
                    sample.value.fault_code == 0U &&
                    std::isfinite(sample.value.pos_rad) &&
                    std::isfinite(sample.value.vel_rad_s) &&
                    std::isfinite(sample.value.torque_nm);
        }

        device::MotorCommand output(device::MotorCommandMode expected_mode, std::uint32_t now_ms) const noexcept {
            const device::MotorCommand zero{.mode = expected_mode};
            if (!valid_ ||
                command_.mode != expected_mode ||
                !commandValid(command_) ||
                !messaging::sampleFresh(
                    now_ms,
                    timestamp_ms_,
                    command_timeout_ms_)) {

                return zero;
            }

            messaging::Sample<device::MotorState> feedback{};

            if (!readFeedback(feedback, now_ms)) {
                return zero;
            }

            return command_;
        }
    private:
        Driver driver_;
        device::MotorCommand command_{};
        std::uint32_t timestamp_ms_{0U};
        bool valid_{false};
        std::uint32_t command_timeout_ms_{100U};
        std::uint32_t feedback_timeout_ms_{100U};
    };
}