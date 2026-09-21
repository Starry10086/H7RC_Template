#pragma once

#include "platform/stm32/can_bus.hpp"
#include "platform/stm32/spi_bus.hpp"
#include "platform/stm32/i2c_bus.hpp"
#include "platform/stm32/uart_port.hpp"
#include "platform/stm32/usb_cdc.hpp"
#include "robot/link/host_link.hpp"
#include "robot/control/control_input_hub.hpp"
#include "robot/telemetry/telemetry_hub.hpp"
#include "robot/robot.hpp"
#include "spi.h"
#include "i2c.h"
#include "usart.h"
#include "dma_storage.hpp"

#include <cstdint>
#include <cstddef>
#include <atomic>

namespace app {

namespace{
    inline constexpr platform::UartPortConfig rx_only_uart{
        .enable_rx = true,
        .enable_tx = false
    };
}

class App final {
public:
    App() noexcept;

    App(const App&) = delete;
    App& operator=(const App&) = delete;

    bool init() noexcept;
    void controlTick(std::uint32_t now_ms) noexcept;
    void sensorStep(std::uint32_t now_ms, std::uint32_t events) noexcept;
    void linkStep(std::uint32_t now_ms, std::uint32_t events) noexcept;
    void diagnosticsStep() noexcept;

    robot::control::ControlInputHub& controlInputs() noexcept { return control_inputs_; }
    robot::telemetry::TelemetryHub& telemetry() noexcept { return telemetry_; }

    // ================================ 中断桥接 ================================
    void onFdcanRxFifo0Interrupt(FDCAN_HandleTypeDef& handle) noexcept;
    void onSpiTxRxCompleteInterrupt(SPI_HandleTypeDef& handle) noexcept;
    void onSpiErrorInterrupt(SPI_HandleTypeDef& handle) noexcept;
    void onSpiAbortCompleteInterrupt(SPI_HandleTypeDef& handle) noexcept;
    void onI2cTransferCompleteInterrupt(I2C_HandleTypeDef& handle) noexcept;
    void onI2cErrorInterrupt(I2C_HandleTypeDef& handle) noexcept;
    void onI2cAbortCompleteInterrupt(I2C_HandleTypeDef& handle) noexcept;
    void onUartRxEventInterrupt(UART_HandleTypeDef& handle, uint16_t dma_position) noexcept;
    void onUartTxCompleteInterrupt(UART_HandleTypeDef& handle) noexcept;
    void onUartErrorInterrupt(UART_HandleTypeDef& handle, uint32_t hal_error) noexcept;
    void onUartTxAbortCompleteInterrupt(UART_HandleTypeDef& handle) noexcept;
    void onUsbCdcConfigFromIsr() noexcept;
    void onUsbCdcDeconfigFromIsr() noexcept;
    void onUsbCdcControlLineStateFromIsr(uint16_t state) noexcept;
    std::size_t onUsbCdcReceiveFromIsr(uint8_t* data, std::size_t size) noexcept;
    void onUsbCdcTransmitCompleteFromIsr() noexcept;

private:
    platform::CanBus can1_{hfdcan1};
    platform::CanBus can2_{hfdcan2};
    platform::CanBus can3_{hfdcan3};
    platform::SpiBus spi2_{hspi2};
    platform::I2cBus i2c2_{hi2c2};
    platform::UartPort uart10_{huart10, app::dma_storage::uart10, rx_only_uart};
    platform::UsbCdc usb_cdc_{};

    robot::control::ControlInputHub control_inputs_{};
    robot::telemetry::TelemetryHub telemetry_{};

    robot::Robot robot_;
    robot::link::HostLink host_link_;

    bool initialized_{false};
    std::atomic<std::uint32_t> motor_tx_failed_ticks_{0U};
};

 App& instance() noexcept;

} // namespace app
