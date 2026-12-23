#include "bmi088.hpp"

#include <array>
#include <cstring>

namespace device {

namespace {

constexpr uint8_t kReadBit = 0x80U;
constexpr uint8_t kWriteMask = 0x7FU;

constexpr uint8_t kAccelChipIdReg = 0x00U;
constexpr uint8_t kGyroChipIdReg = 0x00U;
constexpr uint8_t kExpectedAccelId = 0x1EU;
constexpr uint8_t kExpectedGyroId = 0x0FU;

constexpr uint8_t kAccelXyzReg = 0x12U;
constexpr uint8_t kGyroXyzReg = 0x02U;

constexpr uint8_t kAccelConfReg = 0x40U;
constexpr uint8_t kAccelRangeReg = 0x41U;
constexpr uint8_t kAccelPowerConfReg = 0x7CU;
constexpr uint8_t kAccelPowerCtrlReg = 0x7DU;

constexpr uint8_t kGyroRangeReg = 0x0FU;
constexpr uint8_t kGyroBandwidthReg = 0x10U;

// 200 Hz, ±6g, ±2000 deg/s
constexpr uint8_t kAccelNormal200Hz = 0xA9U;
constexpr uint8_t kAccelRange6g = 0x01U;
constexpr uint8_t kAccelPowerActive = 0x00U;
constexpr uint8_t kAccelMeasureEnable = 0x04U;
constexpr uint8_t kGyroRange2000Dps = 0x00U;
constexpr uint8_t kGyro200Hz23Hz = 0x04U;

constexpr float kAccelScale = 9.80665f / 5460.0f;           // ±6g -> m/s^2
constexpr float kGyroScale = 0.017453292519943f / 16.384f;  // ±2000 dps -> rad/s

struct RegWriteItem {
    bool is_gyro;
    uint8_t reg;
    uint8_t val;
    bool need_power_delay;
};

constexpr std::array<RegWriteItem, 6U> kInitSequence{
    RegWriteItem{false, kAccelPowerConfReg, kAccelPowerActive, true},
    RegWriteItem{false, kAccelPowerCtrlReg, kAccelMeasureEnable, true},
    RegWriteItem{false, kAccelConfReg, kAccelNormal200Hz, false},
    RegWriteItem{false, kAccelRangeReg, kAccelRange6g, false},
    RegWriteItem{true, kGyroRangeReg, kGyroRange2000Dps, false},
    RegWriteItem{true, kGyroBandwidthReg, kGyro200Hz23Hz, false},
};

} // namespace

Bmi088::Bmi088(const IoOps& io,
               uint8_t* tx_buf,
               uint8_t* rx_buf,
               const Config& config) noexcept
    : io_(io)
    , tx_(tx_buf)
    , rx_(rx_buf)
    , config_(config) {}

bool Bmi088::init() noexcept {
    ready_ = false;
    fault_ = Bmi088Fault::None;
    consecutive_errors_ = 0U;

    if (io_.transfer == nullptr || io_.delayMs == nullptr ||
        tx_ == nullptr || rx_ == nullptr) {
        return fail(Bmi088Fault::InvalidConfig);
    }

    if (config_.boot_wait_ms > 0U) {
        io_.delayMs(io_.ctx, config_.boot_wait_ms);
    }

    // 第一次加速度计 SPI 读取用于将其从默认 I2C 模式切换至 SPI 模式
    if (!readAccel(kAccelChipIdReg, 1U)) {
        return fail(Bmi088Fault::TransferFailed);
    }
    if (!readAccel(kAccelChipIdReg, 1U)) {
        return fail(Bmi088Fault::TransferFailed);
    }
    accel_chip_id_ = rx_[2];
    if (accel_chip_id_ != kExpectedAccelId) {
        return fail(Bmi088Fault::BadAccelId);
    }

    if (!readGyro(kGyroChipIdReg, 1U)) {
        return fail(Bmi088Fault::TransferFailed);
    }
    gyro_chip_id_ = rx_[1];
    if (gyro_chip_id_ != kExpectedGyroId) {
        return fail(Bmi088Fault::BadGyroId);
    }

    for (const auto& item : kInitSequence) {
        const bool ok = item.is_gyro
            ? writeGyro(item.reg, item.val)
            : writeAccel(item.reg, item.val);
        if (!ok) {
            return fail(Bmi088Fault::TransferFailed);
        }
        if (item.need_power_delay && config_.power_change_wait_ms > 0U) {
            io_.delayMs(io_.ctx, config_.power_change_wait_ms);
        }
    }

    ready_ = true;
    return true;
}

bool Bmi088::sample(uint32_t now_ms) noexcept {
    if (!ready_) {
        return false;
    }

    // 加速度计读帧：reg + dummy + 6B 数据（有效数据位于 rx_[2..7]）
    if (!readAccel(kAccelXyzReg, 6U)) {
        return handleSampleError();
    }
    const float ax = static_cast<float>(readInt16Le(&rx_[2])) * kAccelScale;
    const float ay = static_cast<float>(readInt16Le(&rx_[4])) * kAccelScale;
    const float az = static_cast<float>(readInt16Le(&rx_[6])) * kAccelScale;

    // 陀螺仪读帧：reg + 6B 数据（有效数据位于 rx_[1..6]）
    if (!readGyro(kGyroXyzReg, 6U)) {
        return handleSampleError();
    }
    const float gx = static_cast<float>(readInt16Le(&rx_[1])) * kGyroScale;
    const float gy = static_cast<float>(readInt16Le(&rx_[3])) * kGyroScale;
    const float gz = static_cast<float>(readInt16Le(&rx_[5])) * kGyroScale;

    consecutive_errors_ = 0U;
    data_.accel_m_s2[0] = ax;
    data_.accel_m_s2[1] = ay;
    data_.accel_m_s2[2] = az;
    data_.gyro_rad_s[0] = gx;
    data_.gyro_rad_s[1] = gy;
    data_.gyro_rad_s[2] = gz;
    data_.timestamp_ms = now_ms;
    ++data_.sequence;
    data_.valid = true;
    return true;
}

bool Bmi088::handleSampleError() noexcept {
    ++total_errors_;
    if (consecutive_errors_ < 0xFFU) {
        ++consecutive_errors_;
    }
    const uint8_t limit = (config_.max_consecutive_errors > 0U) ? config_.max_consecutive_errors : 1U;
    if (consecutive_errors_ >= limit) {
        return fail(Bmi088Fault::TransferFailed);
    }
    return false;
}

bool Bmi088::readAccel(uint8_t reg, uint8_t data_len) noexcept {
    const uint16_t total = static_cast<uint16_t>(data_len + 2U);
    if (data_len == 0U || total > kMinBufferSize) {
        return false;
    }
    std::memset(tx_, 0, total);
    std::memset(rx_, 0, total);
    tx_[0] = static_cast<uint8_t>(reg | kReadBit);
    return io_.transfer(io_.ctx, false, tx_, rx_, total);
}

bool Bmi088::readGyro(uint8_t reg, uint8_t data_len) noexcept {
    const uint16_t total = static_cast<uint16_t>(data_len + 1U);
    if (data_len == 0U || total > kMinBufferSize) {
        return false;
    }
    std::memset(tx_, 0, total);
    std::memset(rx_, 0, total);
    tx_[0] = static_cast<uint8_t>(reg | kReadBit);
    return io_.transfer(io_.ctx, true, tx_, rx_, total);
}

bool Bmi088::writeAccel(uint8_t reg, uint8_t val) noexcept {
    tx_[0] = static_cast<uint8_t>(reg & kWriteMask);
    tx_[1] = val;
    rx_[0] = 0U;
    rx_[1] = 0U;
    return io_.transfer(io_.ctx, false, tx_, rx_, 2U);
}

bool Bmi088::writeGyro(uint8_t reg, uint8_t val) noexcept {
    tx_[0] = static_cast<uint8_t>(reg & kWriteMask);
    tx_[1] = val;
    rx_[0] = 0U;
    rx_[1] = 0U;
    return io_.transfer(io_.ctx, true, tx_, rx_, 2U);
}

bool Bmi088::fail(Bmi088Fault reason) noexcept {
    fault_ = reason;
    ready_ = false;
    return false;
}

int16_t Bmi088::readInt16Le(const uint8_t* p) noexcept {
    const auto raw = static_cast<uint16_t>(
        static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8U));
    return (raw >= 0x8000U)
        ? static_cast<int16_t>(static_cast<int32_t>(raw) - 0x10000)
        : static_cast<int16_t>(raw);
}

} // namespace device
