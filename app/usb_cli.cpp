#include "app/usb_cli.hpp"
#include "app/robot_config.hpp"
#include "bsp/timebase.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace app {

namespace {

constexpr uint32_t kRefreshPeriodMs = 20U; // 50 Hz 刷新，安全裕度远小于 100 ms 超时

// 台架调试安全限幅，防止敲错数字打飞机械臂
constexpr float kMaxGm6020TorqueNm = 1.5f;
constexpr float kMaxMitPosRad = 12.5f;
constexpr float kMaxMitVelRadS = 10.0f;
constexpr float kMaxMitKp = 80.0f;
constexpr float kMaxMitKd = 5.0f;
constexpr float kMaxMitTorqueNm = 5.0f;
constexpr float kMaxChassisVelMS = 1.5f;
constexpr float kMaxChassisOmegaRadS = 3.0f;

bool tokenEquals(const char* begin, std::size_t len, const char* literal) noexcept {
    return std::strlen(literal) == len && std::strncmp(begin, literal, len) == 0;
}

} // namespace

UsbCli::UsbCli(bsp::UsbCdc& usb,
               DataHub& hub,
               PowerCallback power_cb,
               void* power_ctx) noexcept
    : usb_(usb)
    , hub_(hub)
    , power_cb_(power_cb)
    , power_ctx_(power_ctx) {}

void UsbCli::step() noexcept {
    std::array<uint8_t, 64U> rx{};
    const std::size_t n = usb_.read(rx.data(), rx.size(), kRefreshPeriodMs);
    const uint32_t now_ms = bsp::nowMs();

    // 串口断开或主机关闭终端时立即清零，确保安全泄力
    if (!usb_.hostReady()) {
        if (chassis_held_ || std::any_of(motor_held_.begin(), motor_held_.end(), [](bool v) { return v; })) {
            clearHeldCommands(now_ms, true);
        }
        line_len_ = 0U;
        line_overflow_ = false;
        return;
    }

    for (std::size_t i = 0U; i < n; ++i) {
        feedByte(static_cast<char>(rx[i]), now_ms);
    }

    if ((now_ms - last_refresh_ms_) >= kRefreshPeriodMs) {
        last_refresh_ms_ = now_ms;
        refreshHeldCommands(now_ms);
    }
}

void UsbCli::feedByte(char ch, uint32_t now_ms) noexcept {
    if (ch == '\r' || ch == '\n') {
        if (line_overflow_) {
            writeText("ERR: line too long\r\n");
        } else if (line_len_ > 0U) {
            line_[line_len_] = '\0';
            executeLine(now_ms);
        }
        line_len_ = 0U;
        line_overflow_ = false;
        return;
    }

    if (ch == '\b' || ch == 0x7F) {
        if (line_len_ > 0U && !line_overflow_) {
            --line_len_;
        }
        return;
    }

    if (line_len_ + 1U < line_.size()) {
        line_[line_len_++] = ch;
    } else {
        line_overflow_ = true;
    }
}

const char* UsbCli::skipSpaces(const char* p) noexcept {
    while (*p == ' ' || *p == '\t') {
        ++p;
    }
    return p;
}

bool UsbCli::parseFloatToken(const char*& p, float& out) noexcept {
    p = skipSpaces(p);
    if (*p == '\0') {
        return false;
    }
    char* end = nullptr;
    const float val = std::strtof(p, &end);
    if (end == p || !std::isfinite(val)) {
        return false;
    }
    if (*end != '\0' && *end != ' ' && *end != '\t') {
        return false;
    }
    p = end;
    out = val;
    return true;
}

void UsbCli::executeLine(uint32_t now_ms) noexcept {
    const char* p = skipSpaces(line_.data());
    if (*p == '\0') {
        return;
    }

    const char* cmd_begin = p;
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        ++p;
    }
    const auto cmd_len = static_cast<std::size_t>(p - cmd_begin);

    if (tokenEquals(cmd_begin, cmd_len, "help") || tokenEquals(cmd_begin, cmd_len, "?")) {
        printHelp();
        return;
    }

    if (tokenEquals(cmd_begin, cmd_len, "stat")) {
        printStatus(now_ms);
        return;
    }

    if (tokenEquals(cmd_begin, cmd_len, "stop") || tokenEquals(cmd_begin, cmd_len, "s")) {
        clearHeldCommands(now_ms, true);
        writeText("OK: all motors zeroed\r\n");
        return;
    }

    if (tokenEquals(cmd_begin, cmd_len, "arm")) {
        if (power_cb_ != nullptr) {
            power_cb_(power_ctx_, ArmPowerAction::Arm);
        }
        writeText("OK: MIT motors arm requested (RS01 + DM4310)\r\n");
        return;
    }

    if (tokenEquals(cmd_begin, cmd_len, "disarm")) {
        clearHeldCommands(now_ms, true);
        if (power_cb_ != nullptr) {
            power_cb_(power_ctx_, ArmPowerAction::Disarm);
        }
        writeText("OK: MIT motors disarm requested\r\n");
        return;
    }

    // j1 <torque_nm>  (GM6020 ID=5)
    if (tokenEquals(cmd_begin, cmd_len, "j1")) {
        float torque = 0.0f;
        if (!parseFloatToken(p, torque) || *skipSpaces(p) != '\0') {
            writeText("Usage: j1 <torque_nm>\r\n");
            return;
        }
        torque = std::clamp(torque, -kMaxGm6020TorqueNm, kMaxGm6020TorqueNm);
        const std::size_t idx = toIndex(MotorIndex::joint1);
        motor_cmds_[idx] = MotorCommand{
            .mode = MotorCommandMode::Torque,
            .torque_nm = torque,
        };
        motor_held_[idx] = true;
        (void)hub_.publishMotorCmd(MotorIndex::joint1, motor_cmds_[idx], now_ms);
        writeFmt("OK: j1(GM6020) torque=%.3f Nm\r\n", static_cast<double>(torque));
        return;
    }

    // j2/j3 <pos> <vel> <kp> <kd> <tau>  (RS01 / DM4310 MIT)
    if (tokenEquals(cmd_begin, cmd_len, "j2") || tokenEquals(cmd_begin, cmd_len, "j3")) {
        const bool is_j2 = tokenEquals(cmd_begin, cmd_len, "j2");
        float pos = 0.0f, vel = 0.0f, kp = 0.0f, kd = 0.0f, tau = 0.0f;
        if (!parseFloatToken(p, pos) ||
            !parseFloatToken(p, vel) ||
            !parseFloatToken(p, kp) ||
            !parseFloatToken(p, kd) ||
            !parseFloatToken(p, tau) ||
            *skipSpaces(p) != '\0') {
            writeFmt("Usage: %s <pos_rad> <vel_rad_s> <kp> <kd> <torque_nm>\r\n", is_j2 ? "j2" : "j3");
            return;
        }

        const MotorIndex index = is_j2 ? MotorIndex::joint2 : MotorIndex::joint3;
        const std::size_t idx = toIndex(index);
        motor_cmds_[idx] = MotorCommand{
            .mode = MotorCommandMode::Mit,
            .pos_rad = std::clamp(pos, -kMaxMitPosRad, kMaxMitPosRad),
            .vel_rad_s = std::clamp(vel, -kMaxMitVelRadS, kMaxMitVelRadS),
            .torque_nm = std::clamp(tau, -kMaxMitTorqueNm, kMaxMitTorqueNm),
            .kp = std::clamp(kp, 0.0f, kMaxMitKp),
            .kd = std::clamp(kd, 0.0f, kMaxMitKd),
        };
        motor_held_[idx] = true;
        (void)hub_.publishMotorCmd(index, motor_cmds_[idx], now_ms);
        writeFmt("OK: %s(%s) pos=%.3f vel=%.3f kp=%.2f kd=%.2f tau=%.3f\r\n",
                 is_j2 ? "j2" : "j3",
                 is_j2 ? "RS01" : "DM4310",
                 static_cast<double>(motor_cmds_[idx].pos_rad),
                 static_cast<double>(motor_cmds_[idx].vel_rad_s),
                 static_cast<double>(motor_cmds_[idx].kp),
                 static_cast<double>(motor_cmds_[idx].kd),
                 static_cast<double>(motor_cmds_[idx].torque_nm));
        return;
    }

    // chassis <vx> <vy> <omega>
    if (tokenEquals(cmd_begin, cmd_len, "chassis")) {
        float vx = 0.0f, vy = 0.0f, omega = 0.0f;
        if (!parseFloatToken(p, vx) ||
            !parseFloatToken(p, vy) ||
            !parseFloatToken(p, omega) ||
            *skipSpaces(p) != '\0') {
            writeText("Usage: chassis <vx_m_s> <vy_m_s> <omega_rad_s>\r\n");
            return;
        }
        chassis_cmd_ = ChassisVelCmd{
            .vx_m_s = std::clamp(vx, -kMaxChassisVelMS, kMaxChassisVelMS),
            .vy_m_s = std::clamp(vy, -kMaxChassisVelMS, kMaxChassisVelMS),
            .omega_rad_s = std::clamp(omega, -kMaxChassisOmegaRadS, kMaxChassisOmegaRadS),
        };
        chassis_held_ = true;
        hub_.publishChassisCmd(chassis_cmd_, now_ms);
        writeFmt("OK: chassis vx=%.2f vy=%.2f w=%.2f\r\n",
                 static_cast<double>(chassis_cmd_.vx_m_s),
                 static_cast<double>(chassis_cmd_.vy_m_s),
                 static_cast<double>(chassis_cmd_.omega_rad_s));
        return;
    }

    writeText("ERR: unknown cmd (type 'help')\r\n");
}

void UsbCli::refreshHeldCommands(uint32_t now_ms) noexcept {
    if (chassis_held_) {
        hub_.publishChassisCmd(chassis_cmd_, now_ms);
    }
    for (std::size_t i = 0U; i < kMotorCount; ++i) {
        if (motor_held_[i]) {
            (void)hub_.publishMotorCmd(static_cast<MotorIndex>(i), motor_cmds_[i], now_ms);
        }
    }
}

void UsbCli::clearHeldCommands(uint32_t now_ms, bool send_zero_now) noexcept {
    chassis_held_ = false;
    chassis_cmd_ = {};
    if (send_zero_now) {
        hub_.publishChassisCmd(chassis_cmd_, now_ms);
    }

    for (std::size_t i = 0U; i < kMotorCount; ++i) {
        motor_held_[i] = false;
        const MotorCommandMode mode =
            (i == toIndex(MotorIndex::joint2) || i == toIndex(MotorIndex::joint3))
                ? MotorCommandMode::Mit
                : MotorCommandMode::Torque;
        motor_cmds_[i] = MotorCommand{.mode = mode};
        if (send_zero_now) {
            (void)hub_.publishMotorCmd(static_cast<MotorIndex>(i), motor_cmds_[i], now_ms);
        }
    }
}

void UsbCli::printHelp() noexcept {
    writeText(
        "Commands (end with \\n or \\r\\n):\r\n"
        "  arm                           - enable RS01 & DM4310\r\n"
        "  disarm                        - disable RS01 & DM4310 & stop all\r\n"
        "  stop | s                      - zero all commands immediately\r\n"
        "  j1 <tau>                      - GM6020(ID5) torque [-1.5..1.5] Nm\r\n"
        "  j2 <pos> <vel> <kp> <kd> <t>  - RS01(ID3) MIT control\r\n"
        "  j3 <pos> <vel> <kp> <kd> <t>  - DM4310(ID3/0x23) MIT control\r\n"
        "  chassis <vx> <vy> <omega>     - chassis velocity cmd\r\n"
        "  stat                          - show arm/sensor live feedback\r\n");
}

void UsbCli::printStatus(uint32_t now_ms) noexcept {
    MotorTelemetrySnapshot snap{};
    const bool has_motors = hub_.snapshotMotors(snap);

    const auto print_joint = [&](const char* name, MotorIndex index) {
        const std::size_t idx = toIndex(index);
        if (!has_motors || !snap.valid[idx]) {
            writeFmt("  %s: NO_DATA\r\n", name);
            return;
        }
        const auto& s = snap.motors[idx];
        const bool online = bsp::sampleFresh(now_ms, s.timestamp_ms, config::kMotorFeedbackTimeoutMs);
        writeFmt("  %s: %s pos=%.3f vel=%.3f tau=%.3f T=%.1f fault=0x%lx\r\n",
                 name,
                 online ? "ON " : "OFF",
                 static_cast<double>(s.value.pos_rad),
                 static_cast<double>(s.value.vel_rad_s),
                 static_cast<double>(s.value.torque_nm),
                 static_cast<double>(s.value.temperature_c),
                 static_cast<unsigned long>(s.value.fault_code));
    };

    print_joint("j1(GM6020)", MotorIndex::joint1);
    print_joint("j2(RS01)  ", MotorIndex::joint2);
    print_joint("j3(DM4310)", MotorIndex::joint3);

    bsp::Sample<ImuState> imu{};
    if (hub_.readImuState(imu) && bsp::sampleFresh(now_ms, imu.timestamp_ms, config::kBmi088OfflineTimeoutMs)) {
        writeFmt("  imu: ON  acc=(%.2f,%.2f,%.2f) gyro=(%.2f,%.2f,%.2f)\r\n",
                 static_cast<double>(imu.value.accel_m_s2[0]),
                 static_cast<double>(imu.value.accel_m_s2[1]),
                 static_cast<double>(imu.value.accel_m_s2[2]),
                 static_cast<double>(imu.value.gyro_rad_s[0]),
                 static_cast<double>(imu.value.gyro_rad_s[1]),
                 static_cast<double>(imu.value.gyro_rad_s[2]));
    } else {
        writeText("  imu: OFF\r\n");
    }

    LaserTelemetrySnapshot lasers{};
    const bool has_lasers = hub_.snapshotLasers(lasers);
    constexpr const char* kLaserNames[kLaserCount] = {"front", "back", "left", "right"};
    for (std::size_t i = 0U; i < kLaserCount; ++i) {
        if (!has_lasers || !lasers.valid[i]) {
            continue;
        }
        const auto& s = lasers.lasers[i];
        const bool online = bsp::sampleFresh(now_ms, s.timestamp_ms, config::kLaserOfflineTimeoutMs);
        if (!online) {
            writeFmt("  laser[%s]: OFF\r\n", kLaserNames[i]);
        } else if (s.value.fault) {
            writeFmt("  laser[%s]: FAULT\r\n", kLaserNames[i]);
        } else {
            writeFmt("  laser[%s]: ON  %lu mm\r\n",
                     kLaserNames[i],
                     static_cast<unsigned long>(s.value.distance_mm));
        }
    }
}

void UsbCli::writeText(const char* text) noexcept {
    if (text == nullptr || !usb_.hostReady()) {
        return;
    }
    const std::size_t len = std::strlen(text);
    if (len > 0U) {
        (void)usb_.write(reinterpret_cast<const uint8_t*>(text), len, 50U);
    }
}

void UsbCli::writeFmt(const char* fmt, ...) noexcept {
    if (fmt == nullptr || !usb_.hostReady()) {
        return;
    }
    char buf[160]{};
    std::va_list args;
    va_start(args, fmt);
    const int n = std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0) {
        const std::size_t len = std::min(static_cast<std::size_t>(n), sizeof(buf) - 1U);
        (void)usb_.write(reinterpret_cast<const uint8_t*>(buf), len, 50U);
    }
}

} // namespace app
