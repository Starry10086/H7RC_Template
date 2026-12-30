#include "app/rtos_entry.h"
#include "app/app.hpp"
#include "bsp/timebase.hpp"

#include "FreeRTOS.h"
#include "main.h"
#include "stm32h7xx.h"
#include "stm32h7xx_hal_tim.h"
#include "task.h"
#include "tim.h"

#include <atomic>
#include <cstdint>

extern "C" {
alignas(8) __attribute__((section(".freertos_heap"))) uint8_t ucHeap[configTOTAL_HEAP_SIZE];
}

namespace {

std::atomic<TaskHandle_t> g_control_task{nullptr};
std::atomic<TaskHandle_t> g_sensor_task{nullptr};
std::atomic<TaskHandle_t> g_laser_task{nullptr};
std::atomic<TaskHandle_t> g_link_task{nullptr};
std::atomic<uint32_t> g_control_missed_ticks{0U};

uint32_t g_last_cyccnt{0U};
uint64_t g_accumulated_cycles{0ULL};

uint32_t g_prev_total_runtime{0U};
uint32_t g_prev_idle_runtime{0U};

} // namespace

// 覆盖 freertos.c 中的 __weak 空实现，利用 DWT->CYCCNT 驱动 FreeRTOS 运行时 CPU 统计
extern "C" void configureTimerForRunTimeStats(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    g_last_cyccnt = 0U;
    g_accumulated_cycles = 0ULL;
}

extern "C" unsigned long getRunTimeCounterValue(void) {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = DWT->CYCCNT;
    g_accumulated_cycles += static_cast<uint32_t>(now - g_last_cyccnt);
    g_last_cyccnt = now;
    const auto scaled = static_cast<unsigned long>(g_accumulated_cycles >> 9U);
    if (primask == 0U) {
        __enable_irq();
    }
    return scaled;
}

extern "C" void AppRtos_Init(void) {
    if (!app::instance().init()) {
        Error_Handler();
    }
}

extern "C" void AppRtos_ControlTask(void) {
    g_control_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);

    __HAL_TIM_SET_COUNTER(&htim7, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK) {
        Error_Handler();
    }

    for (;;) {
        const uint32_t releases = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (releases > 1U) {
            g_control_missed_ticks.fetch_add(releases - 1U, std::memory_order_relaxed);
        }
        app::instance().controlTick();
    }
}

extern "C" void AppRtos_SensorTask(void) {
    g_sensor_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);

    // 调度器启动后执行传感器上电初始化
    app::instance().initSensors();

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app::instance().sensorStep(bsp::nowMs());
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5U));
    }
}

extern "C" void AppRtos_LaserTask(void) {
    g_laser_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app::instance().laserStep(bsp::nowMs());
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1U));
    }
}

extern "C" void AppRtos_LinkTask(void) {
    g_link_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);

    for (;;) {
        app::instance().linkStep();
    }
}

extern "C" void AppRtos_DiagnosticTask(void) {
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000U));
        app::instance().diagnosticsStep();
    }
}

extern "C" void AppRtos_ControlTickFromIsr(void) {
    const TaskHandle_t task = g_control_task.load(std::memory_order_acquire);
    if (task == nullptr) {
        return;
    }
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &woken);
    portYIELD_FROM_ISR(woken);
}

extern "C" uint32_t AppRtos_ControlMissedTicks(void) {
    return g_control_missed_ticks.load(std::memory_order_relaxed);
}

extern "C" uint32_t AppRtos_ControlStackHighWaterMark(void) {
    const TaskHandle_t task = g_control_task.load(std::memory_order_acquire);
    return (task != nullptr) ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task)) : 0U;
}

extern "C" uint32_t AppRtos_SensorStackHighWaterMark(void) {
    const TaskHandle_t task = g_sensor_task.load(std::memory_order_acquire);
    return (task != nullptr) ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task)) : 0U;
}

extern "C" uint32_t AppRtos_LaserStackHighWaterMark(void) {
    const TaskHandle_t task = g_laser_task.load(std::memory_order_acquire);
    return (task != nullptr) ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task)) : 0U;
}

extern "C" uint32_t AppRtos_LinkStackHighWaterMark(void) {
    const TaskHandle_t task = g_link_task.load(std::memory_order_acquire);
    return (task != nullptr) ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task)) : 0U;
}

extern "C" uint32_t AppRtos_CpuUsagePermille(void) {
    const auto total_now = static_cast<uint32_t>(getRunTimeCounterValue());
    const uint32_t idle_now = ulTaskGetIdleRunTimeCounter();

    const uint32_t total_delta = total_now - g_prev_total_runtime;
    const uint32_t idle_delta = idle_now - g_prev_idle_runtime;
    g_prev_total_runtime = total_now;
    g_prev_idle_runtime = idle_now;

    if (total_delta == 0U || idle_delta >= total_delta) {
        return 0U;
    }
    const uint64_t busy = total_delta - idle_delta;
    return static_cast<uint32_t>((busy * 1000ULL) / total_delta);
}
