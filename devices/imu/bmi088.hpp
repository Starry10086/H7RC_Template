#pragma once

// 独立设备驱动：BMI088 六轴 IMU (SPI)，仅依赖 C++20 标准库，可直接移植至裸机或 RTOS 工程。

#include <cstddef>
#include <cstdint>

namespace device {

enum class Bmi088Fault : uint8_t {
    None = 0,
    InvalidConfig,
    TransferFailed,
    BadAccelId,
    BadGyroId,
};

class Bmi088 final {
public:
    static constexpr std::size_t kMinBufferSize = 16U;

    // 底层 SPI 与延时回调表：既可接 FreeRTOS DMA 信号量，也可接裸机阻塞 HAL_SPI + HAL_Delay
    struct IoOps {
        void* ctx{nullptr};
        // is_gyro == false 访问加速度计，true 访问陀螺仪；len <= kMinBufferSize
        bool (*transfer)(void* ctx,
                         bool is_gyro,
                         const uint8_t* tx,
                         uint8_t* rx,
                         uint16_t len) noexcept{nullptr};
        void (*delayMs)(void* ctx, uint32_t ms) noexcept{nullptr};
    };

    struct Config {
        uint32_t boot_wait_ms{30U};
        uint32_t power_change_wait_ms{5U};
        // 连续采样失败达到该阈值才判定为故障失联，避免偶发单次 SPI 干扰导致永久锁死
        uint8_t max_consecutive_errors{10U};
    };

    struct Data {
        float accel_m_s2[3]{};
        float gyro_rad_s[3]{};
        uint32_t timestamp_ms{0U};
        uint32_t sequence{0U};
        bool valid{false};
    };

    // tx_buf 与 rx_buf 长度均不少于 kMinBufferSize（STM32H7 DMA 场景传入 .dma_buffer 地址即可）
    Bmi088(const IoOps& io,
           uint8_t* tx_buf,
           uint8_t* rx_buf) noexcept
        : Bmi088(io, tx_buf, rx_buf, Config{}) {}

    Bmi088(const IoOps& io,
           uint8_t* tx_buf,
           uint8_t* rx_buf,
           const Config& config) noexcept;

    Bmi088(const Bmi088&) = delete;
    Bmi088& operator=(const Bmi088&) = delete;

    // 顺序执行上电等待、I2C->SPI 切换、Chip ID 校验及 200Hz/±6g/±2000dps 寄存器配置
    bool init() noexcept;

    // 读取一次六轴原始数据并更新内部 Data（单次失败不锁死，连续超限才标记失联）
    bool sample(uint32_t now_ms = 0U) noexcept;

    bool ready() const noexcept { return ready_; }
    Bmi088Fault fault() const noexcept { return fault_; }
    uint8_t accelChipId() const noexcept { return accel_chip_id_; }
    uint8_t gyroChipId() const noexcept { return gyro_chip_id_; }
    uint8_t consecutiveErrors() const noexcept { return consecutive_errors_; }
    uint32_t totalErrors() const noexcept { return total_errors_; }
    const Data& data() const noexcept { return data_; }

private:
    bool readAccel(uint8_t reg, uint8_t data_len) noexcept;
    bool readGyro(uint8_t reg, uint8_t data_len) noexcept;
    bool writeAccel(uint8_t reg, uint8_t val) noexcept;
    bool writeGyro(uint8_t reg, uint8_t val) noexcept;
    bool fail(Bmi088Fault reason) noexcept;
    bool handleSampleError() noexcept;

    static int16_t readInt16Le(const uint8_t* p) noexcept;

    IoOps io_{};
    uint8_t* tx_{nullptr};
    uint8_t* rx_{nullptr};
    Config config_{};

    Data data_{};
    Bmi088Fault fault_{Bmi088Fault::None};
    uint8_t accel_chip_id_{0U};
    uint8_t gyro_chip_id_{0U};
    uint8_t consecutive_errors_{0U};
    uint32_t total_errors_{0U};
    bool ready_{false};
};

} // namespace device
