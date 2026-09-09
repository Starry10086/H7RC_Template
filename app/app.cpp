#include "app/app.hpp"
#include "app/app_entry.h"
#include "devices/laser/MTL1.hpp"
#include "platform/segger/rtt.hpp"
#include "components/logging/log.hpp"
#include "components/messaging/state_topic.hpp"
#include "devices/motors/motor_state.hpp"
#include "platform/stm32/timebase.hpp"
#include "stm32h7xx_hal_fdcan.h"
#include "stm32h7xx_hal_spi.h"
#include "app/dma_storage.hpp"
#include "devices/imu/bmi088.hpp"

namespace app {

namespace {

const device::Bmi088Config bmi088_config{
    .accel_chip_select{
        GPIOC,
        GPIO_PIN_0,
        true
    },
    .gyro_chip_select{
        GPIOC,
        GPIO_PIN_3,
        true
    },
};


const device::MTL1Config mtl1_config{
    .rx_budget_bytes = 512U,
    .offline_timeout_ms = 100U,
};

App application{};

} // namespace

App::App() noexcept
    : robot_(can1_,
            can2_,
            can3_, 
            spi2_, 
            uart10_,
            app::dma_storage::bmi088,
            bmi088_config,
            mtl1_config)
    , host_link_(usb_cdc_, robot_.topics()) {}

bool App::init() noexcept {
    if (initialized_) {
        return true;
    }

    platform::rtt::init();
    if (!uart10_.init()) {
        LOG_ERROR("UART10 initialization failed");
        return false;
    }

    if (!robot_.init()) {
        LOG_ERROR("Robot initialization failed");
        return false;
    }

    robot_.armMotorOutputs();

    initialized_ = true;
    LOG_INFO(
        "Robot initialized; RS01 and DM4310 "
        "zero-torque streams started");

    return true;
}

void App::process() noexcept {
    if (!initialized_) {
        return;
    }

    // 先处理 CAN，设备收到反馈后会更新对应的 StateTopic。
    robot_.processCanRx();

    const uint32_t now_ms = platform::nowMs();

    spi2_.process(now_ms);
    i2c2_.process(now_ms);
    uart10_.process(now_ms);
    robot_.processDevices(now_ms);

    // 先收上位机命令，这样本拍发下来的底盘速度(0x02)当拍就能被
    // ChassisController 消费掉，不用等到下一拍。
    host_link_.processRx(now_ms);

    // 被上位机直控力矩(0x03)的底盘轮要跳过速度环，否则命令会被覆盖。
    robot_.processControllers(now_ms, host_link_.wheelDirectMask(now_ms));

    if (!robot_.processMotorTx(now_ms)) {
        LOG_WARN_THROTTLE(
            1000U,
            "One or more motor frames failed to queue");
    }

    // 组遥测帧入队，再把发送缓冲真正推给 USB。
    host_link_.processTx(now_ms);
    usb_cdc_.processTx();

    auto& topics = robot_.topics();

    messaging::StateSample<device::MotorState> motor_sample{};
    messaging::StateSample<device::LaserDistance> laser_sample{};

    if (topics.mtl1_distance.read(laser_sample)) {
        const uint32_t age_ms =
            static_cast<uint32_t>(
                now_ms - laser_sample.timestamp_ms);

        const bool online = messaging::isFresh(
            now_ms,
            laser_sample.timestamp_ms,
            100U);

        const double distance_m =
            static_cast<double>(
                laser_sample.value.distance_mm) /
            1000.0;

        LOG_INFO_THROTTLE(
            200U,
            "MTL1 %s distance=%.3f m age=%lu ms",
            online ? "ONLINE" : "STALE",
            distance_m,
            static_cast<unsigned long>(age_ms));
    } else {
        LOG_WARN_THROTTLE(
            1000U,
            "MTL1 NO_DATA");
    }
    // if (topics.rs01_state.read(sample)) {
    //     const uint32_t age_ms =
    //         static_cast<uint32_t>(
    //             now_ms - sample.timestamp_ms);
    //     const bool online = messaging::isFresh(
    //         now_ms, sample.timestamp_ms, 10U);

    //     LOG_INFO_THROTTLE(
    //         200U,
    //         "RS01 %s pos=%.3f vel=%.3f "
    //         "torque=%.3f temp=%.1f faults=0x%02lX age=%lu ms",
    //         online ? "ONLINE" : "STALE",
    //         static_cast<double>(sample.value.position_rad),
    //         static_cast<double>(sample.value.velocity_rad_s),
    //         static_cast<double>(sample.value.torque_nm),
    //         static_cast<double>(sample.value.temperature_c),
    //         static_cast<unsigned long>(sample.value.fault_code),
    //         static_cast<unsigned long>(age_ms));
    // } else {
    //     LOG_WARN_THROTTLE(
    //         1000U,
    //         "RS01(motor=0x03 host=0xFD) NO_DATA");
    // }

    // if (topics.dm4310_state.read(sample)) {
    //     const uint32_t age_ms =
    //         static_cast<uint32_t>(
    //             now_ms - sample.timestamp_ms);
    //     const bool online = messaging::isFresh(
    //         now_ms, sample.timestamp_ms, 10U);

    //     LOG_INFO_THROTTLE(
    //         200U,
    //         "DM4310 %s pos=%.3f vel=%.3f "
    //         "torque=%.3f temp=%.1f fault=0x%02lX age=%lu ms",
    //         online ? "ONLINE" : "STALE",
    //         static_cast<double>(sample.value.position_rad),
    //         static_cast<double>(sample.value.velocity_rad_s),
    //         static_cast<double>(sample.value.torque_nm),
    //         static_cast<double>(sample.value.temperature_c),
    //         static_cast<unsigned long>(sample.value.fault_code),
    //         static_cast<unsigned long>(age_ms));
    // } else {
    //     LOG_WARN_THROTTLE(
    //         1000U,
    //         "DM4310(tx=0x01 feedback=0x11) NO_DATA");
    // }

    if (topics.chassis.right_front.state.read(motor_sample)) {
        const uint32_t age_ms =
            static_cast<uint32_t>(now_ms - motor_sample.timestamp_ms);
        const bool online = messaging::isFresh(
            now_ms, motor_sample.timestamp_ms, 100U);

        LOG_INFO_THROTTLE(
            200U,
            "RF(0x202) %s pos=%.3f rad vel=%.3f rad/s "
            "torque=%.3f Nm temp=%.1f C age=%lu ms",
            online ? "ONLINE" : "STALE",
            static_cast<double>(motor_sample.value.pos_rad),
            static_cast<double>(motor_sample.value.vel_rad_s),
            static_cast<double>(motor_sample.value.torque_nm),
            static_cast<double>(motor_sample.value.temperature_c),
            static_cast<unsigned long>(age_ms));
    } else {
        LOG_WARN_THROTTLE(
            1000U,
            "RF(0x202) NO_DATA");
    }
}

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

App& instance() noexcept {
    return application;
}

} // namespace app

extern "C" {
    bool App_Init(void) {
        return app::instance().init();
    }

    void App_Process(void) {
        app::instance().process();
    }
}
