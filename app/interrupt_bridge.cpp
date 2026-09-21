#include "app/app.hpp"
#include "app/rtos_entry.h"
#include "usb_bridge.h"
#include "stm32h7xx_hal_uart.h"

#include <cstdint>

// =============================== FDCAN ================================
namespace app{
    void App::onFdcanRxFifo0Interrupt(
        FDCAN_HandleTypeDef& handle) noexcept {
        if (&handle == &can1_.handle()) {
            can1_.onRxFifo0Interrupt();
        } else if (&handle == &can2_.handle()) {
            can2_.onRxFifo0Interrupt();
        } else if (&handle == &can3_.handle()) {
            can3_.onRxFifo0Interrupt();
        }
    }
}

extern "C"{
    void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs){
        if(hfdcan == nullptr) return;

        if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0){
            return;
        }
        app::instance().onFdcanRxFifo0Interrupt(*hfdcan);
    }
} 

// ============================== SPI ================================
namespace app{
    void App::onSpiTxRxCompleteInterrupt(SPI_HandleTypeDef& handle) noexcept{
        if(&handle == &spi2_.handle()){
            spi2_.onTxRxCompleteInterrupt();
        }
    }
    void App::onSpiErrorInterrupt(SPI_HandleTypeDef& handle) noexcept{
        if(&handle == &spi2_.handle()){
            spi2_.onErrorInterrupt();
        }
    }
    void App::onSpiAbortCompleteInterrupt(SPI_HandleTypeDef& handle) noexcept{
        if(&handle == &spi2_.handle()){
            spi2_.onAbortCompleteInterrupt();
        }
    }
}
extern "C" {
    void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi){
        if(hspi == nullptr) return;
        app::instance().onSpiTxRxCompleteInterrupt(*hspi);
        AppRtos_NotifySensorFromIsr(1UL << 0U);
    }
    void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi){
        if(hspi == nullptr) return;
        app::instance().onSpiErrorInterrupt(*hspi);
        AppRtos_NotifySensorFromIsr(1UL << 0U);
    }
    void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef* hspi){
        if(hspi == nullptr) return;
        app::instance().onSpiAbortCompleteInterrupt(*hspi);
        AppRtos_NotifySensorFromIsr(1UL << 0U);
    }
} 

// ============================ I2C ================================
namespace app{
    void App::onI2cTransferCompleteInterrupt(I2C_HandleTypeDef& handle) noexcept{
        if(&handle == &i2c2_.handle()){
            i2c2_.onTransferCompleteInterrupt();
        }
    }
    void App::onI2cErrorInterrupt(I2C_HandleTypeDef& handle) noexcept{
        if(&handle == &i2c2_.handle()){
            i2c2_.onErrorInterrupt();
        }
    }
    void App::onI2cAbortCompleteInterrupt(I2C_HandleTypeDef& handle) noexcept{
        if(&handle == &i2c2_.handle()){
            i2c2_.onAbortCompleteInterrupt();
        }
    }
}
extern "C" {
    void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef* hi2c){
        if(hi2c == nullptr) return;
        app::instance().onI2cTransferCompleteInterrupt(*hi2c);
        AppRtos_NotifySensorFromIsr(1UL << 1U);
    }
    void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef* hi2c){
        if(hi2c == nullptr) return;
        app::instance().onI2cTransferCompleteInterrupt(*hi2c);
        AppRtos_NotifySensorFromIsr(1UL << 1U);
    }
    void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c){
        if(hi2c == nullptr) return;
        app::instance().onI2cTransferCompleteInterrupt(*hi2c);
        AppRtos_NotifySensorFromIsr(1UL << 1U);
    }
    void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
        if(hi2c == nullptr) return;
        app::instance().onI2cTransferCompleteInterrupt(*hi2c);
        AppRtos_NotifySensorFromIsr(1UL << 1U);
    }
    void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c){
        if(hi2c == nullptr) return;
        app::instance().onI2cErrorInterrupt(*hi2c);
        AppRtos_NotifySensorFromIsr(1UL << 1U);
    }
    void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *hi2c){
        if(hi2c == nullptr) return;
        app::instance().onI2cAbortCompleteInterrupt(*hi2c);
        AppRtos_NotifySensorFromIsr(1UL << 1U);
    }
}

// ============================ UART ================================
namespace app{
    void App::onUartRxEventInterrupt(UART_HandleTypeDef& handle, uint16_t dma_position) noexcept {
        if (&handle == &uart10_.handle()) {
            uart10_.onRxEventInterrupt(dma_position);
        }
    }
    void App::onUartTxCompleteInterrupt(UART_HandleTypeDef& handle) noexcept {
        // if (&handle == &uart1_.handle()) {
        //     uart1_.onTxCompleteInterrupt();
        // }
    }
    void App::onUartErrorInterrupt(UART_HandleTypeDef& handle, uint32_t hal_error) noexcept {
        if (&handle == &uart10_.handle()) {
            uart10_.onErrorInterrupt(hal_error);
        }
    }
    void App::onUartTxAbortCompleteInterrupt(UART_HandleTypeDef& handle) noexcept {
        // if (&handle == &uart1_.handle()) {
        //     uart1_.onTxAbortCompleteInterrupt();
        // }
    }
}
extern "C"{
    void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size){
        if(huart == nullptr) return;
        app::instance().onUartRxEventInterrupt(*huart, Size);
        AppRtos_NotifySensorFromIsr(1UL << 2U);
    }
    void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart){
        if(huart == nullptr) return;
        app::instance().onUartTxCompleteInterrupt(*huart);
    }
    void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart){
        if(huart == nullptr) return;
        const uint32_t hal_error = HAL_UART_GetError(huart);
        app::instance().onUartErrorInterrupt(*huart, hal_error);
        AppRtos_NotifySensorFromIsr(1UL << 2U);
    }
    void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *huart){
        if(huart == nullptr) return;
        app::instance().onUartTxAbortCompleteInterrupt(*huart);
    }
}

// ========================== USB CDC ================================
namespace app{
    void App::onUsbCdcConfigFromIsr() noexcept {
        usb_cdc_.onConfigFromIsr();
    }
    void App::onUsbCdcDeconfigFromIsr() noexcept {
        usb_cdc_.onDeconfigFromIsr();
    }
    void App::onUsbCdcControlLineStateFromIsr(uint16_t state) noexcept {
        usb_cdc_.onControlLineStateFromIsr(state);
    }
    std::size_t App::onUsbCdcReceiveFromIsr(uint8_t* data, std::size_t size) noexcept {
        return usb_cdc_.onReceiveFromIsr(data, size);
    }
    void App::onUsbCdcTransmitCompleteFromIsr() noexcept {
        usb_cdc_.onTransmitCompleteFromIsr();
    }
}
extern "C"{
    void AppUsb_OnConfigFromIsr(void){
        app::instance().onUsbCdcConfigFromIsr();
    }
    void AppUsb_OnDeconfigFromIsr(void){
        app::instance().onUsbCdcDeconfigFromIsr();
    }
    void AppUsb_OnControlLineStateFromIsr(uint16_t state){
        app::instance().onUsbCdcControlLineStateFromIsr(state);
    }
    size_t AppUsb_OnReceiveFromIsr(uint8_t *data, size_t size){
        const size_t accepted = app::instance().onUsbCdcReceiveFromIsr(data, size);
        if(accepted != 0U){
            AppRtos_NotifyLinkFromIsr(1UL << 0U);
        }
        return accepted;
    }
    void AppUsb_OnTransmitCompleteFromIsr(void){
        app::instance().onUsbCdcTransmitCompleteFromIsr();
        AppRtos_NotifyLinkFromIsr(1UL << 1U);
    }
}
