#pragma once

#include "platform/stm32/can_bus.hpp"
#include "robot/motor/motor.hpp"

#include <cstdint>

namespace robot::motor{

template<typename Driver>
class MitMotorTx final{
public:
    MitMotorTx(platform::CanBus& bus,
               motor::Motor<Driver>& motor) noexcept
    : bus_(bus)
    , motor_(motor) {}

    void requestEnable() noexcept{
        if constexpr (requires(Driver& driver) { driver.makeSetMitModeFrame(); }) {
            state_ = State::StopPending;
        } 
        else {
            state_ = State::EnablePending;
        }
    }
    void requestDisable() noexcept{
        state_ = State::DisablePending;
    }
    bool process(uint32_t now_ms) noexcept{
        switch(state_){
            case State::Disable:
                return true;
            break;
            case State::EnablePending:
                if(!bus_.send(motor_.driver().makeEnableFrame())){
                    return false;
                }
                state_ = State::Active;
                return true;
            break;
            case State::StopPending:
                if constexpr (requires(Driver& driver) { driver.makeSetMitModeFrame(); }) {
                    if(!bus_.send(motor_.driver().makeDisableFrame())){
                        return false;
                    }
                    state_ = State::ModePending;
                } 
                else {
                    state_ = State::EnablePending;
                }
                return true;
            break;
            case State::ModePending:
                if constexpr (requires(Driver& driver) { driver.makeSetMitModeFrame(); }) {
                    if(!bus_.send(motor_.driver().makeSetMitModeFrame())){
                        return false;
                    }
                }
                state_ = State::EnablePending;
                return true;
            break;
            case State::DisablePending:
                if(!bus_.send(motor_.driver().makeDisableFrame())){
                    return false;
                }
                state_ = State::Disable;
                return true;
            break;
            case State::Active:
                return send(motor_.output(device::MotorCommandMode::Mit, now_ms));
            break;
        }
        return false;
    }

    bool sendZero()noexcept{
        return send(device::MotorCommand{.mode = device::MotorCommandMode::Mit});
    }
private:
    enum class State : std::uint8_t{
        Disable,
        StopPending,
        ModePending,
        EnablePending,
        Active,
        DisablePending
    };
    bool send(const device::MotorCommand& cmd) noexcept{
        return bus_.send(motor_.driver().makeMitControlFrame(
            cmd.pos_rad,
            cmd.vel_rad_s,
            cmd.kp,
            cmd.kd,
            cmd.torque_nm
        ));
    }

    platform::CanBus& bus_;
    motor::Motor<Driver>& motor_;
    State state_{State::Disable};
};

}
