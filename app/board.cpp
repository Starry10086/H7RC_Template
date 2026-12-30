#include "app/board.hpp"
#include "app/usb_bridge.h"
#include "bsp/log.hpp"

namespace app {

namespace {

DMA_BUFFER Bmi088DmaBuffer g_bmi088_dma{};
DMA_BUFFER bsp::UartDmaStorage g_uart7_dma{};
DMA_BUFFER bsp::UartDmaStorage g_uart10_dma{};

constexpr bsp::UartPortConfig kRxOnlyUart{
    .enable_rx = true,
    .enable_tx = false,
};

} // namespace

Board::Board() noexcept
    : uart10(huart10, g_uart10_dma, kRxOnlyUart)
    , uart7(huart7, g_uart7_dma, kRxOnlyUart)
    , bmi088_dma(g_bmi088_dma) {}

bool Board::init() noexcept {
    bsp::log::init();

    // 初始化时确保 SPI 片选默认拉高释放
    bmi088_accel_cs.setActive(false);
    bmi088_gyro_cs.setActive(false);

    if (!spi2.init()) {
        LOG_ERROR("SPI2 RTOS objects init failed");
        return false;
    }
    if (!i2c2.init()) {
        LOG_ERROR("I2C2 RTOS objects init failed");
        return false;
    }
    if (!uart7.init()) {
        LOG_ERROR("UART7 DMA RX init failed");
        return false;
    }
    if (!uart10.init()) {
        LOG_ERROR("UART10 DMA RX init failed");
        return false;
    }
    if (!usb_cdc.init()) {
        LOG_ERROR("USB CDC RTOS objects init failed");
        return false;
    }
    return true;
}

Board& board() noexcept {
    static Board g_board{};
    return g_board;
}

} // namespace app

// ============================ HAL & USB 中断桥接 ============================
extern "C" {

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs) {
    if (hfdcan == nullptr || (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) {
        return;
    }
    auto& b = app::board();
    if (hfdcan == &b.can1.handle()) {
        b.can1.onRxFifo0Interrupt();
    } else if (hfdcan == &b.can2.handle()) {
        b.can2.onRxFifo0Interrupt();
    } else if (hfdcan == &b.can3.handle()) {
        b.can3.onRxFifo0Interrupt();
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
    auto& b = app::board();
    if (hspi == &b.spi2.handle()) {
        b.spi2.onTxRxCompleteInterrupt();
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi) {
    auto& b = app::board();
    if (hspi == &b.spi2.handle()) {
        b.spi2.onErrorInterrupt();
    }
}

void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef* hspi) {
    auto& b = app::board();
    if (hspi == &b.spi2.handle()) {
        b.spi2.onAbortCompleteInterrupt();
    }
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef* hi2c) {
    auto& b = app::board();
    if (hi2c == &b.i2c2.handle()) {
        b.i2c2.onTransferCompleteInterrupt();
    }
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef* hi2c) {
    auto& b = app::board();
    if (hi2c == &b.i2c2.handle()) {
        b.i2c2.onTransferCompleteInterrupt();
    }
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef* hi2c) {
    auto& b = app::board();
    if (hi2c == &b.i2c2.handle()) {
        b.i2c2.onTransferCompleteInterrupt();
    }
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef* hi2c) {
    auto& b = app::board();
    if (hi2c == &b.i2c2.handle()) {
        b.i2c2.onTransferCompleteInterrupt();
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* hi2c) {
    auto& b = app::board();
    if (hi2c == &b.i2c2.handle()) {
        b.i2c2.onErrorInterrupt();
    }
}

void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef* hi2c) {
    auto& b = app::board();
    if (hi2c == &b.i2c2.handle()) {
        b.i2c2.onAbortCompleteInterrupt();
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
    auto& b = app::board();
    if (huart == &b.uart10.handle()) {
        b.uart10.onRxEventInterrupt(Size);
    } 
    else if (huart == &b.uart7.handle()) {
        b.uart7.onRxEventInterrupt(Size);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
    auto& b = app::board();
    if (huart == &b.uart10.handle()) {
        b.uart10.onTxCompleteInterrupt();
    }
    else if (huart == &b.uart7.handle()) {
        b.uart7.onTxCompleteInterrupt();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    if (huart == nullptr) {
        return;
    }
    auto& b = app::board();
    if (huart == &b.uart10.handle()) {
        b.uart10.onErrorInterrupt(HAL_UART_GetError(huart));
    }
    else if (huart == &b.uart7.handle()) {
        b.uart7.onErrorInterrupt(HAL_UART_GetError(huart));
    }
}

void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef* huart) {
    auto& b = app::board();
    if (huart == &b.uart10.handle()) {
        b.uart10.onTxAbortCompleteInterrupt();
    }
    else if (huart == &b.uart7.handle()) {
        b.uart7.onTxAbortCompleteInterrupt();
    }
}

void AppUsb_OnConfigFromIsr(void) {
    app::board().usb_cdc.onConfigFromIsr();
}

void AppUsb_OnDeconfigFromIsr(void) {
    app::board().usb_cdc.onDeconfigFromIsr();
}

void AppUsb_OnControlLineStateFromIsr(uint16_t state) {
    app::board().usb_cdc.onControlLineStateFromIsr(state);
}

size_t AppUsb_OnReceiveFromIsr(uint8_t* data, size_t size) {
    return app::board().usb_cdc.onReceiveFromIsr(data, size);
}

void AppUsb_OnTransmitCompleteFromIsr(void) {
    app::board().usb_cdc.onTransmitCompleteFromIsr();
}

} // extern "C"
