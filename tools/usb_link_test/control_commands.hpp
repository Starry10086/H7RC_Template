#pragma once

#include "components/protocol/wire_messages.hpp"

#include <array>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace host_test {

struct MotorInfo {
    protocol::MotorSlot slot;
    const char* name;
    const char* alias;
    protocol::MessageId message;
    std::uint8_t type;
    float max_position;
    float max_velocity;
    float max_torque;
};

// 与当前 Robot / HostLink 配置一致。USB 用逻辑槽位，不用 CAN ID 寻址。
// 限幅值对应仓库中的驱动编码范围，不代表机械臂的机械限位。
inline constexpr std::array<MotorInfo, protocol::motor_count> motors{{
    {protocol::MotorSlot::left_front, "lf", "left_front", protocol::MessageId::dji_motor_cmd,
     static_cast<std::uint8_t>(protocol::WireDjiMotorType::m3508), 0, 0, 6},
    {protocol::MotorSlot::right_front, "rf", "right_front", protocol::MessageId::dji_motor_cmd,
     static_cast<std::uint8_t>(protocol::WireDjiMotorType::m3508), 0, 0, 6},
    {protocol::MotorSlot::right_back, "rb", "right_back", protocol::MessageId::dji_motor_cmd,
     static_cast<std::uint8_t>(protocol::WireDjiMotorType::m3508), 0, 0, 6},
    {protocol::MotorSlot::left_back, "lb", "left_back", protocol::MessageId::dji_motor_cmd,
     static_cast<std::uint8_t>(protocol::WireDjiMotorType::m3508), 0, 0, 6},
    {protocol::MotorSlot::joint1, "dm4310", "joint1", protocol::MessageId::dm_motor_cmd,
     static_cast<std::uint8_t>(protocol::WireDmMotorType::dm_j4310_2ec), 12.5F, 45, 12.5F},
    {protocol::MotorSlot::joint2, "rs01", "joint2", protocol::MessageId::rs_motor_cmd,
     static_cast<std::uint8_t>(protocol::WireRsMotorType::rs01), 12.57F, 44, 17},
    {protocol::MotorSlot::joint3, "rs05", "joint3", protocol::MessageId::rs_motor_cmd,
     static_cast<std::uint8_t>(protocol::WireRsMotorType::rs05), 12.5663706F, 33, 17}
}};

static_assert([] {
    for (std::size_t i = 0; i < motors.size(); ++i) {
        if (static_cast<std::size_t>(motors[i].slot) != i) return false;
    }
    return true;
}());

inline int motorIndex(std::string_view name) {
    for (std::size_t i = 0; i < motors.size(); ++i) {
        if (name == motors[i].name || name == motors[i].alias || name == std::to_string(i)) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

inline int jointIndex(std::string_view name) {
    if (name == "joint1") return 4;
    if (name == "joint2") return 5;
    if (name == "joint3") return 6;
    return -1;
}

inline protocol::MotorCmdWire zeroMotor(std::size_t index) {
    return {
        .motor_slot = static_cast<std::uint8_t>(motors[index].slot),
        .motor_type = motors[index].type,
        .mode = static_cast<std::uint8_t>(index < 4 ? protocol::WireMotorMode::torque
                                                  : protocol::WireMotorMode::mit),
        .pos_rad = 0, .vel_rad_s = 0, .torque_nm = 0, .kp = 0, .kd = 0
    };
}

struct ControlState {
    protocol::ChassisVelCmdWire chassis{};
    std::array<protocol::MotorCmdWire, protocol::motor_count> commands{};
    bool wheel_direct{false};
    // 启动和直控 -> 底盘速度时发一轮零力矩，随后让固件的 100 ms 直控窗口过期。
    bool release_wheels{true};

    ControlState() {
        for (std::size_t i = 0; i < commands.size(); ++i) commands[i] = zeroMotor(i);
    }

    void stopChassis() {
        chassis = {};
        wheel_direct = true;
        for (std::size_t i = 0; i < 4; ++i) commands[i] = zeroMotor(i);
    }

    void stopArm() {
        for (std::size_t i = 4; i < commands.size(); ++i) commands[i] = zeroMotor(i);
    }

    void stopAll() { stopChassis(); stopArm(); }

    void enterWheelControl() {
        if (!wheel_direct) stopChassis();
    }
};

enum class Action { none, changed, help, status, quit, watch_off, watch_motors, watch_all, error };

inline bool parseFloat(const std::string& text, float& value) {
    char* end = nullptr;
    errno = 0;
    value = std::strtof(text.c_str(), &end);
    return errno == 0 && end != text.c_str() && *end == '\0' && std::isfinite(value);
}

inline bool inRange(const protocol::MotorCmdWire& cmd, const MotorInfo& info) {
    return protocol::isSane(cmd) && std::abs(cmd.pos_rad) <= info.max_position &&
        std::abs(cmd.vel_rad_s) <= info.max_velocity && std::abs(cmd.torque_nm) <= info.max_torque &&
        cmd.kp <= 500.0F && cmd.kd <= 5.0F;
}

// 整行校验通过才提交，非法输入不会改动任何正在发送的目标。
inline Action processCommand(const std::string& line, ControlState& state, std::string& error) {
    error.clear();
    std::istringstream input(line.substr(0, line.find('#')));
    std::vector<std::string> words;
    for (std::string word; input >> word;) words.push_back(word);
    if (words.empty()) return Action::none;
    const auto fail = [&](const char* reason) { error = reason; return Action::error; };
    const auto& op = words[0];
    if ((op == "q" || op == "quit") && words.size() == 1) return Action::quit;
    if ((op == "h" || op == "help") && words.size() == 1) return Action::help;
    if (op == "status" && words.size() == 1) return Action::status;
    if (op == "watch" && words.size() == 2) {
        if (words[1] == "off") return Action::watch_off;
        if (words[1] == "motors") return Action::watch_motors;
        if (words[1] == "all") return Action::watch_all;
        return fail("用法: watch off|motors|all");
    }

    ControlState next = state;
    if (op == "stop" && words.size() <= 2) {
        const std::string target = words.size() == 1 ? "all" : words[1];
        if (target == "all") next.stopAll();
        else if (target == "chassis") next.stopChassis();
        else if (target == "arm") next.stopArm();
        else {
            const int index = motorIndex(target);
            if (index < 0) return fail("未知电机；输入 h 查看名称");
            if (index < 4) next.enterWheelControl();
            next.commands[index] = zeroMotor(index);
        }
    } else if ((op == "v" || op == "chassis") && words.size() == 4) {
        float vx{}, vy{}, omega{};
        if (!parseFloat(words[1], vx) || !parseFloat(words[2], vy) || !parseFloat(words[3], omega)) {
            return fail("速度必须是有限浮点数");
        }
        next.chassis = {vx, vy, omega};
        if (next.wheel_direct) {
            for (std::size_t i = 0; i < 4; ++i) next.commands[i] = zeroMotor(i);
            next.release_wheels = true;
        }
        next.wheel_direct = false;
    } else if ((op == "joint1" || op == "joint2" || op == "joint3") && words.size() == 6) {
        const int index = jointIndex(op);
        std::array<float, 5> values{};
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (!parseFloat(words[i + 1], values[i])) return fail("参数必须是有限浮点数");
        }
        auto cmd = zeroMotor(static_cast<std::size_t>(index));
        cmd.pos_rad = values[0];
        cmd.vel_rad_s = values[1];
        cmd.kp = values[2];
        cmd.kd = values[3];
        cmd.torque_nm = values[4];
        if (!inRange(cmd, motors[static_cast<std::size_t>(index)])) {
            return fail("关节参数超出驱动范围；位置、速度、力矩、kp 或 kd 无效");
        }
        next.commands[static_cast<std::size_t>(index)] = cmd;
    } else if (op == "arm" && words.size() == 6) {
        std::array<float, 5> values{};
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (!parseFloat(words[i + 1], values[i])) return fail("参数必须是有限浮点数");
        }
        for (std::size_t i = 4; i < motors.size(); ++i) {
            auto cmd = zeroMotor(i);
            cmd.pos_rad = values[i - 4];
            cmd.kp = values[3];
            cmd.kd = values[4];
            if (!inRange(cmd, motors[i])) return fail("关节参数超出驱动范围：位置、kp 或 kd 无效");
            next.commands[i] = cmd;
        }
    } else if (op == "wheel" || op == "torque" || op == "mit" || op == "pos" || op == "vel") {
        const std::size_t expected = op == "mit" ? 7 : op == "pos" ? 5 : op == "vel" ? 4 : 3;
        if (words.size() != expected) return fail("参数数量错误；输入 h 查看用法");
        const int index = motorIndex(words[1]);
        if (index < 0) return fail("未知电机；输入 h 查看名称");
        if ((op == "wheel" && index >= 4) ||
            ((op == "mit" || op == "pos" || op == "vel") && index < 4)) {
            return fail("M3508 只接受 wheel/torque；关节使用 pos/vel/torque/mit");
        }
        std::array<float, 5> values{};
        for (std::size_t i = 2; i < words.size(); ++i) {
            if (!parseFloat(words[i], values[i - 2])) return fail("参数必须是有限浮点数");
        }
        auto cmd = zeroMotor(index);
        if (op == "mit") {
            cmd.pos_rad = values[0]; cmd.vel_rad_s = values[1];
            cmd.kp = values[2]; cmd.kd = values[3]; cmd.torque_nm = values[4];
        } else if (op == "pos") {
            cmd.pos_rad = values[0]; cmd.kp = values[1]; cmd.kd = values[2];
        } else if (op == "vel") {
            cmd.vel_rad_s = values[0]; cmd.kd = values[1];
        } else {
            cmd.torque_nm = values[0];
        }
        if (!inRange(cmd, motors[index])) {
            return fail("参数超出驱动范围；要求 kp=0..500、kd=0..5，位置/速度/力矩范围见 README");
        }
        if (index < 4) next.enterWheelControl();
        next.commands[index] = cmd;
    } else {
        return fail("未知命令或参数数量错误；输入 h 查看用法");
    }
    state = next;
    return Action::changed;
}

} // namespace host_test
