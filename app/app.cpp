#include "app/app.hpp"
#include "app/rtos_entry.h"
#include "devices/laser/MTL1.hpp"
#include "platform/segger/rtt.hpp"
#include "components/logging/log.hpp"
#include "platform/stm32/timebase.hpp"
#include "robot/data/control_input_hub.hpp"
#include "devices/imu/bmi088.hpp"
#include <cstddef>

namespace app {
    namespace{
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
        constexpr device::MTL1Config mtl1_config{
            .rx_budget_bytes = 512U,
            .offline_timeout_ms = 100U,
        };
    }
    App application{};

    App::App() noexcept
        : robot_(can1_, can2_, can3_, spi2_, uart10_,
                app::dma_storage::bmi088, bmi088_config,
                mtl1_config)
        , host_link_(usb_cdc_, control_inputs_, telemetry_) {}

    bool App::init() noexcept {
        if (initialized_) {
            return true;
        }

        platform::rtt::init();
        if(!control_inputs_.init() || !telemetry_.init()){
            LOG_ERROR("App communication objects initialization failed");
            return false;
        }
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
        LOG_INFO("App initialized; motor enable requests pending");

        return true;
    }

    // ================================ 主循环各阶段 ================================
    void App::controlTick(std::uint32_t now_ms) noexcept{
        robot_.processCanRx();
        robot::data::ControlInputSnapshot inputs{};
        control_inputs_.snapshot(inputs);
        now_ms = platform::nowMs();
        robot_.processControl(now_ms, inputs);
        if(!robot_.processMotorTx(now_ms)){
            motor_tx_failed_ticks_.fetch_add(1U, std::memory_order_relaxed);
        };
        robot_.publishMotorTelemetry(telemetry_);
    }
    void App::sensorStep(std::uint32_t now_ms, std::uint32_t events) noexcept{
        (void)events;
        for(std::size_t pass = 0U; pass < 2U; ++pass){
            spi2_.process(now_ms);
            i2c2_.process(now_ms);
            uart10_.process(now_ms);
            robot_.processDevices(now_ms);
        }
        robot_.publishSensorTelemetry(telemetry_);
    }
    void App::linkStep(std::uint32_t now_ms, std::uint32_t events) noexcept{
        (void)events;
        usb_cdc_.processTx();
        host_link_.processRx(now_ms);
        host_link_.processTx(now_ms);
        usb_cdc_.processTx();
    }
    void App::diagnosticsStep() noexcept{
        const auto can2 = can2_.stats();
        LOG_INFO("RTOS missed=%lu tx_failed_ticks=%lu",
            static_cast<unsigned long>(AppRtos_ControlMissedTicks()),
            static_cast<unsigned long>(motor_tx_failed_ticks_.load(std::memory_order_relaxed)));

        LOG_INFO("stack_free_words control=%lu sensor=%lu link=%lu",
            static_cast<unsigned long>(AppRtos_ControlStackHighWaterMark()),
            static_cast<unsigned long>(AppRtos_SensorStackHighWaterMark()),
            static_cast<unsigned long>(AppRtos_LinkStackHighWaterMark()));
        LOG_INFO("CAN2 rx=%lu drop=%lu invalid=%lu hal=%lu tx=%lu rejected=%lu",
            static_cast<unsigned long>(can2.received_frames),
            static_cast<unsigned long>(can2.dropped_frames),
            static_cast<unsigned long>(can2.invalid_frames),
            static_cast<unsigned long>(can2.hal_error),
            static_cast<unsigned long>(can2.queued_transmit_frames),
            static_cast<unsigned long>(can2.rejected_transmit_frames));
    }

    App& instance() noexcept {
        return application;
    }
} // namespace app
