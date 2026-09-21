#include "app/rtos_entry.h"

#include "FreeRTOS.h"
#include "main.h"
#include "portmacro.h"
#include "projdefs.h"
#include "stm32h7xx_hal_tim.h"
#include "task.h"
#include "tim.h"
#include "app/app.hpp"
#include "platform/stm32/timebase.hpp"

#include <atomic>
#include <cstdint>

namespace{
    std::atomic<TaskHandle_t> control_task{nullptr};
    std::atomic<TaskHandle_t> sensor_task{nullptr};
    std::atomic<TaskHandle_t> link_task{nullptr};

    std::atomic<std::uint32_t> control_missed_ticks{0U};

    void notifyTaskFromIsr(std::atomic<TaskHandle_t>& destination, std::uint32_t flags) noexcept{
        if(xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED){
            return;
        }

        const TaskHandle_t task = destination.load(std::memory_order_acquire);
        if(task == nullptr){
            return;
        }

        BaseType_t higher_priority_woken = pdFALSE;
        xTaskNotifyFromISR(task, flags, eSetBits, &higher_priority_woken);
        portYIELD_FROM_ISR(higher_priority_woken);
    }
}

extern "C" void AppRtos_Init(){
    if(!app::instance().init()){
        Error_Handler();
    }
}
extern "C" void AppRtos_ControlTask(){
    control_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);
    __HAL_TIM_SET_COUNTER(&htim7, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    if(HAL_TIM_Base_Start_IT(&htim7)){
        Error_Handler();
    }
    for(;;){
        const std::uint32_t releases = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if(releases > 1U){
            control_missed_ticks.fetch_add(releases - 1U, std::memory_order_relaxed);
        }

        app::instance().controlTick(platform::nowMs());
    }
}
extern "C" void AppRtos_SensorTask(){
    sensor_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);
    for(;;){
        std::uint32_t events = 0U;
        xTaskNotifyWait(0U, UINT32_MAX, &events, pdMS_TO_TICKS(1U));

        app::instance().sensorStep(platform::nowMs(), events);
    }
}
extern "C" void AppRtos_LinkTask(){
    link_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);
    for(;;){
        std::uint32_t events = 0U;
        xTaskNotifyWait(0U, UINT32_MAX, &events, pdMS_TO_TICKS(1U));

        app::instance().linkStep(platform::nowMs(), events);
    }
}
extern "C" void AppRtos_DiagnosticTask(){
    for(;;){
        app::instance().diagnosticsStep();
        vTaskDelay(pdMS_TO_TICKS(100U));
    }
}
extern "C" void AppRtos_ControlTickFromIsr(){
    const TaskHandle_t task = control_task.load(std::memory_order_acquire);
    if(task == nullptr){
        return;
    }

    BaseType_t higher_priority_woken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &higher_priority_woken);
    portYIELD_FROM_ISR(higher_priority_woken);
}
extern "C" void AppRtos_NotifySensorFromIsr(uint32_t flags){
    notifyTaskFromIsr(sensor_task, flags);
}
extern "C" void AppRtos_NotifyLinkFromIsr(uint32_t flags){
    notifyTaskFromIsr(link_task, flags);
}
extern "C" uint32_t AppRtos_ControlMissedTicks(){
    return control_missed_ticks.load(std::memory_order_relaxed);
}
extern "C" uint32_t AppRtos_ControlStackHighWaterMark(){
    const TaskHandle_t task = control_task.load(std::memory_order_acquire);
    if(task == nullptr){
        return 0U;
    }

    return static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task));
}
extern "C" uint32_t AppRtos_SensorStackHighWaterMark(){
    const TaskHandle_t task = sensor_task.load(std::memory_order_acquire);
    if(task == nullptr){
        return 0U;
    }

    return static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task));
}
extern "C" uint32_t AppRtos_LinkStackHighWaterMark(){
    const TaskHandle_t task = link_task.load(std::memory_order_acquire);
    if(task == nullptr){
        return 0U;
    }
    return static_cast<uint32_t>(uxTaskGetStackHighWaterMark(task));
}