#pragma once

#include "app/robot_config.hpp"
#include "bsp/can_bus.hpp"
#include "bsp/dma_buffer.hpp"
#include "bsp/i2c_bus.hpp"
#include "bsp/spi_bus.hpp"
#include "bsp/uart_port.hpp"
#include "bsp/usb_cdc.hpp"

#include "fdcan.h"
#include "i2c.h"
#include "main.h"
#include "spi.h"
#include "usart.h"

#include <array>
#include <cstdint>

namespace app {

struct Bmi088DmaBuffer {
    alignas(32) std::array<uint8_t, 16> tx{};
    alignas(32) std::array<uint8_t, 16> rx{};
};

struct Board {
    bsp::CanBus can1{hfdcan1};
    bsp::CanBus can2{hfdcan2};
    bsp::CanBus can3{hfdcan3};

    bsp::SpiBus spi2{hspi2};
    bsp::SpiChipSelect bmi088_accel_cs{config::kBmi088AccelCsPort, config::kBmi088AccelCsPin, true};
    bsp::SpiChipSelect bmi088_gyro_cs{config::kBmi088GyroCsPort, config::kBmi088GyroCsPin, true};

    bsp::I2cBus i2c2{hi2c2};
    bsp::UartPort uart10;
    bsp::UartPort uart7;
    bsp::UsbCdc usb_cdc{};

    Bmi088DmaBuffer& bmi088_dma;

    Board() noexcept;
    Board(const Board&) = delete;
    Board& operator=(const Board&) = delete;

    bool init() noexcept;
};

Board& board() noexcept;

} // namespace app
