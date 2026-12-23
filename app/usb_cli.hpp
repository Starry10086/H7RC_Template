#pragma once

#include "app/data_hub.hpp"
#include "bsp/usb_cdc.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace app {

enum class ArmPowerAction : uint8_t {
    None = 0U,
    Arm = 1U,
    Disarm = 2U,
};

// 临时 USB 虚拟串口文本调车终端（仅在 LinkTask 中调用；后续接 micro-ROS 时可直接替换）
class UsbCli final {
public:
    using PowerCallback = void (*)(void* ctx, ArmPowerAction action) noexcept;

    UsbCli(bsp::UsbCdc& usb,
           DataHub& hub,
           PowerCallback power_cb,
           void* power_ctx) noexcept;

    UsbCli(const UsbCli&) = delete;
    UsbCli& operator=(const UsbCli&) = delete;

    // 阻塞等待 USB 输入（最长 20 ms），解析整行命令并按 50 Hz 刷新保持中的测试指令
    void step() noexcept;

private:
    void feedByte(char ch, uint32_t now_ms) noexcept;
    void executeLine(uint32_t now_ms) noexcept;
    void refreshHeldCommands(uint32_t now_ms) noexcept;
    void clearHeldCommands(uint32_t now_ms, bool send_zero_now) noexcept;

    void printHelp() noexcept;
    void printStatus(uint32_t now_ms) noexcept;
    void writeText(const char* text) noexcept;
    void writeFmt(const char* fmt, ...) noexcept
#if defined(__GNUC__)
        __attribute__((format(printf, 2, 3)))
#endif
        ;

    static const char* skipSpaces(const char* p) noexcept;
    static bool parseFloatToken(const char*& p, float& out) noexcept;

    bsp::UsbCdc& usb_;
    DataHub& hub_;
    PowerCallback power_cb_{nullptr};
    void* power_ctx_{nullptr};

    std::array<char, 96U> line_{};
    std::size_t line_len_{0U};
    bool line_overflow_{false};

    // 保持中的手动测试目标（每 20 ms 刷入 DataHub，避免触发 100 ms 安全超时）
    bool chassis_held_{false};
    ChassisVelCmd chassis_cmd_{};

    std::array<bool, kMotorCount> motor_held_{};
    std::array<MotorCommand, kMotorCount> motor_cmds_{};
    uint32_t last_refresh_ms_{0U};
};

} // namespace app
