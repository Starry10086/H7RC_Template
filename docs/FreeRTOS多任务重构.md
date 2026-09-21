# FreeRTOS 多任务重构：可直接抄写的实现方案

下面的内容不会修改仓库文件。你可以按文件名和顺序，将代码手动加入当前工程。

代码以以下条件为准：

- CubeMX 生成 FreeRTOS CMSIS-RTOS v2。
- 使用 STM32H723、Cortex-M7、GCC。
- USB 协议、CAN 协议、Topic 数据结构和消息周期保持兼容。
- `ControlTask` 使用 TIM7 产生 1 kHz 控制节拍。
- `SensorTask` 处理 SPI、I2C、UART、BMI088、MTL1。
- `LinkTask` 处理 USB 下行和 USB 上行。
- `DiagnosticsTask` 处理日志和统计。
- 所有 FreeRTOS 对象静态分配。
- 不修改 PID 参数语义。

## 一、最终任务结构

```text
ControlTask      优先级最高，TIM7 每 1 ms 唤醒
SensorTask       处理传感器 DMA 和设备状态机
LinkTask         处理 USB 收发
DiagnosticsTask  低优先级日志任务
```

数据流为：

```mermaid
flowchart TD
    HOST["上位机"]

    HOST --> USBOUT["USB OUT"]
    USBOUT --> USBRX["UsbCdc RX SPSC"]
    USBRX --> LINK["LinkTask"]
    LINK --> DEC["COBS/CRC/字段校验"]
    DEC --> INPUT["ControlInputHub<br/>最新命令"]

    TIM7["TIM7 1 kHz"] --> CTRL["ControlTask"]
    CANIRQ["FDCAN RX ISR"] --> CANQ["CAN SPSC"]
    CANQ --> CTRL
    INPUT --> CTRL

    CTRL --> FEEDBACK["CAN反馈路由"]
    FEEDBACK --> ARBITER["命令有效期和模式仲裁"]
    ARBITER --> PID["底盘解算和轮速PID"]
    PID --> GUARD["反馈/故障/超时保护"]
    GUARD --> CANTX["MotorTxScheduler"]
    CANTX --> CAN["FDCAN TX"]

    DMAIRQ["SPI/I2C/UART DMA ISR"] --> SENSOR["SensorTask"]
    SENSOR --> BMI["BMI088状态机"]
    SENSOR --> MTL["MTL1解析器"]

    CTRL --> MOTORSTATE["电机状态快照"]
    BMI --> IMUSTATE["IMU状态快照"]
    MTL --> LASERSTATE["激光状态快照"]

    MOTORSTATE --> TELEMETRY["TelemetryHub"]
    IMUSTATE --> TELEMETRY
    LASERSTATE --> TELEMETRY

    TELEMETRY --> LINKTX["LinkTask"]
    LINKTX --> ENCODE["HostLink周期编码"]
    ENCODE --> USBTX["UsbCdc TX双缓冲"]
    USBTX --> USBIN["USB IN"]
    USBIN --> HOST
```

## 二、FreeRTOSConfig.h

CubeMX 生成 `FreeRTOSConfig.h` 后，确认以下配置存在。

```c
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>
#include <stddef.h>

extern uint32_t SystemCoreClock;

#define configENABLE_FPU                         1
#define configENABLE_MPU                         0

#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   0
#define configUSE_TICKLESS_IDLE                  0

#define configCPU_CLOCK_HZ                       (SystemCoreClock)
#define configTICK_RATE_HZ                       ((TickType_t)1000)

#define configMAX_PRIORITIES                     56
#define configMINIMAL_STACK_SIZE                 ((uint16_t)256)
#define configMAX_TASK_NAME_LEN                  24

#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         0
#define configTOTAL_HEAP_SIZE                    ((size_t)0)

#define configUSE_IDLE_HOOK                      1
#define configUSE_TICK_HOOK                      0
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configUSE_MALLOC_FAILED_HOOK             0

#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_TRACE_FACILITY                 1
#define configUSE_16_BIT_TICKS                   0
#define configUSE_MUTEXES                        1
#define configUSE_COUNTING_SEMAPHORES            1
#define configUSE_RECURSIVE_MUTEXES              0

#define configUSE_TIMERS                         1
#define configTIMER_TASK_PRIORITY                2
#define configTIMER_QUEUE_LENGTH                 4
#define configTIMER_TASK_STACK_DEPTH             256

#define configPRIO_BITS                          4

#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

#define configASSERT(x)                                      \
    do {                                                     \
        if ((x) == 0) {                                      \
            taskDISABLE_INTERRUPTS();                       \
            for (;;) {                                      \
            }                                                \
        }                                                    \
    } while (0)

#define INCLUDE_vTaskDelay                       1
#define INCLUDE_vTaskDelayUntil                  1
#define INCLUDE_vTaskDelete                      1
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_xTaskGetSchedulerState           1
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define INCLUDE_eTaskGetState                    1
#define INCLUDE_xTimerPendFunctionCall            1

#define configUSE_OS2_THREAD_SUSPEND_RESUME      1
#define configUSE_OS2_EVENTFLAGS_FROM_ISR        1
#define configUSE_OS2_THREAD_FLAGS               1
#define configUSE_OS2_TIMER                      1
#define configUSE_OS2_MUTEX                      1

#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler

#endif
```

任务栈通过 CMSIS 属性提供静态内存，因此所有 `osThreadNew()` 都必须填写：

```c
.cb_mem
.cb_size
.stack_mem
.stack_size
```

不能让 `osThreadNew()` 因为属性不完整而尝试动态分配。

## 三、CubeMX 外设配置

### 1. FreeRTOS

在 CubeMX 中：

```text
Middleware > FreeRTOS
Interface: CMSIS_V2
Heap: 不使用动态堆
```

配置四个任务：

| 任务 | Entry | CMSIS优先级 | 栈大小 |
|---|---|---:|---:|
| controlTask | StartControlTask | osPriorityRealtime | 8192 bytes |
| sensorTask | StartSensorTask | osPriorityHigh | 6144 bytes |
| linkTask | StartLinkTask | osPriorityAboveNormal | 6144 bytes |
| diagnosticsTask | StartDiagnosticsTask | osPriorityLow | 4096 bytes |

### 2. HAL时基

使用 TIM6 作为 HAL 时基：

```text
System Core > SYS > Timebase Source = TIM6
TIM6频率 = 1 kHz
TIM6中断优先级 = 4
```

TIM6 只调用 `HAL_IncTick()`，不调用任何 FreeRTOS `FromISR` 接口。TIM6 和
TIM7 共用一个 `HAL_TIM_PeriodElapsedCallback()`，该回调统一放在
`stm32h7xx_hal_timebase_tim.c` 中；不要在 `app/interrupt_bridge.cpp` 再定义同名
回调。TIM6 分支先递增 HAL tick，TIM7 分支再通知 `ControlTask`。

### 3. TIM7控制时基

打开 TIM7：

```text
Clock Source       = Internal Clock
Prescaler          = 274
Counter Period     = 999
Auto-reload        = Disable
Interrupt Priority = 5
```

当前定时器时钟为 275 MHz：

```text
275 MHz / (274 + 1) / (999 + 1) = 1000 Hz
```

在 `main.c` 初始化外设时增加：

```c
MX_TIM7_Init();
```

`MX_TIM7_Init()` 必须在启动调度器前调用，且应位于 `MX_DMA_Init()` 之后。

### 4. 中断优先级

| 中断 | 优先级 | 是否调用FreeRTOS FromISR |
|---|---:|---|
| TIM6 | 4 | 否 |
| TIM7 | 5 | 是 |
| FDCAN1/2/3 | 6 | 当前不直接调用 |
| SPI2及DMA | 7 | 是 |
| I2C2及DMA | 7 | 是 |
| USART10及DMA | 7 | 是 |
| USB OTG HS | 7 | 是 |
| SysTick | 15 | FreeRTOS内部 |
| PendSV | 15 | FreeRTOS内部 |

`HAL_NVIC_SetPriority()` 使用的是逻辑优先级数字，例如：

```c
HAL_NVIC_SetPriority(TIM7_IRQn, 5, 0);
HAL_NVIC_SetPriority(USART10_IRQn, 7, 0);
HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 7, 0);
```

不要填写 `0x50`。`0x50` 是 FreeRTOS 写入 BASEPRI 的寄存器编码，不是 HAL 的优先级参数。
凡是会调用 `xxxFromISR()` 的中断，优先级数字必须大于等于
`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（这里是 5），因此只能使用
`5..15`，不能使用 `0..4`。

## 四、跨任务最新值容器

新增文件：

```text
components/messaging/latest_value.hpp
```

代码：

```cpp
#pragma once

#include "FreeRTOS.h"
#include "queue.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace messaging {

template<typename T>
class LatestValue final {
    static_assert(std::is_trivially_copyable_v<T>);

public:
    bool init() noexcept {
        handle_ = xQueueCreateStatic(
            1U,
            sizeof(T),
            storage_.data(),
            &control_block_);

        return handle_ != nullptr;
    }

    bool publish(const T& value) noexcept {
        if (handle_ == nullptr) {
            return false;
        }

        return xQueueOverwrite(handle_, &value) == pdPASS;
    }

    bool read(T& value) const noexcept {
        if (handle_ == nullptr) {
            return false;
        }

        return xQueuePeek(
            handle_,
            &value,
            0U) == pdPASS;
    }

private:
    StaticQueue_t control_block_{};

    alignas(portBYTE_ALIGNMENT)
    std::array<std::uint8_t, sizeof(T)> storage_{};

    QueueHandle_t handle_{nullptr};
};

} // namespace messaging
```

`LatestValue<T>` 的队列容量固定为 1，底层存储区严格使用
`sizeof(T)` 字节并按 `portBYTE_ALIGNMENT` 对齐，因此它只适合传递可直接复制的
值类型。项目中的命令和状态样本应保留以下编译期检查：

```cpp
static_assert(
    std::is_trivially_copyable_v<
        messaging::CommandSample<device::MotorCommand>>);

static_assert(
    std::is_trivially_copyable_v<
        messaging::StateSample<device::MotorState>>);
```

这个容器的语义是：

```text
新值到来
    ↓
覆盖旧值
    ↓
消费者永远读取最新值
```

它适合：

- 底盘速度命令
- 单个电机最新命令
- 电机状态
- IMU状态
- 激光距离

它不适合必须逐条处理的数据。原始 CAN 帧、UART 字节流仍然使用现有 SPSC RingBuffer。

## 五、ControlInputHub

新增：

```text
robot/control/control_input_hub.hpp
robot/control/control_input_hub.cpp
```

### control_input_hub.hpp

```cpp
#pragma once

#include "components/messaging/latest_value.hpp"
#include "components/messaging/command_topic.hpp"
#include "devices/motors/motor_command.hpp"
#include "robot/chassis/chassis_types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace robot {

enum class MotorSlot : std::uint8_t {
    left_front = 0U,
    right_front,
    right_back,
    left_back,
    dm4310,
    rs01,
    count
};

inline constexpr std::size_t motor_count =
    static_cast<std::size_t>(MotorSlot::count);

constexpr std::size_t toIndex(MotorSlot slot) noexcept {
    return static_cast<std::size_t>(slot);
}

struct ControlInputSnapshot {
    messaging::CommandSample<ChassisVelCmd> chassis{};
    bool chassis_valid{false};

    std::array<
        messaging::CommandSample<device::MotorCommand>,
        motor_count> motors{};

    std::array<bool, motor_count> motor_valid{};
};

class ControlInputHub final {
public:
    bool init() noexcept;

    bool publishChassis(
        const ChassisVelCmd& command,
        std::uint32_t timestamp_ms) noexcept;

    bool publishMotor(
        MotorSlot slot,
        const device::MotorCommand& command,
        std::uint32_t timestamp_ms) noexcept;

    bool snapshot(ControlInputSnapshot& output) const noexcept;

private:
    messaging::LatestValue<
        messaging::CommandSample<ChassisVelCmd>> chassis_{};

    std::array<
        messaging::LatestValue<
            messaging::CommandSample<device::MotorCommand>>,
        motor_count> motors_{};

    std::uint32_t chassis_sequence_{0U};
    std::array<std::uint32_t, motor_count> motor_sequences_{};
};

} // namespace robot
```

### control_input_hub.cpp

```cpp
#include "robot/control/control_input_hub.hpp"

namespace robot {

bool ControlInputHub::init() noexcept {
    if (!chassis_.init()) {
        return false;
    }

    for (auto& motor : motors_) {
        if (!motor.init()) {
            return false;
        }
    }

    return true;
}

bool ControlInputHub::publishChassis(
    const ChassisVelCmd& command,
    std::uint32_t timestamp_ms) noexcept {

    messaging::CommandSample<ChassisVelCmd> sample{
        .value = command,
        .timestamp_ms = timestamp_ms,
        .sequence = ++chassis_sequence_
    };

    return chassis_.publish(sample);
}

bool ControlInputHub::publishMotor(
    MotorSlot slot,
    const device::MotorCommand& command,
    std::uint32_t timestamp_ms) noexcept {

    const std::size_t index = toIndex(slot);

    if (index >= motor_count) {
        return false;
    }

    messaging::CommandSample<device::MotorCommand> sample{
        .value = command,
        .timestamp_ms = timestamp_ms,
        .sequence = ++motor_sequences_[index]
    };

    return motors_[index].publish(sample);
}

bool ControlInputHub::snapshot(
    ControlInputSnapshot& output) const noexcept {

    output = {};

    output.chassis_valid = chassis_.read(output.chassis);

    for (std::size_t i = 0U; i < motor_count; ++i) {
        output.motor_valid[i] = motors_[i].read(output.motors[i]);
    }

    return true;
}

} // namespace robot
```

注意：时间戳使用命令真正收到的时间，而不是控制任务读取的时间。

## 六、TelemetryHub

新增：

```text
robot/telemetry/telemetry_hub.hpp
robot/telemetry/telemetry_hub.cpp
```

### telemetry_hub.hpp

```cpp
#pragma once

#include "components/messaging/latest_value.hpp"
#include "components/messaging/state_topic.hpp"
#include "devices/imu/imu_state.hpp"
#include "devices/laser/laser_distance.hpp"
#include "devices/motors/motor_state.hpp"
#include "robot/control/control_input_hub.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace robot {

class TelemetryHub final {
public:
    bool init() noexcept;

    bool publishMotor(
        MotorSlot slot,
        const messaging::StateSample<device::MotorState>& sample) noexcept;

    bool publishImu(
        const messaging::StateSample<device::ImuState>& sample) noexcept;

    bool publishLaser(
        const messaging::StateSample<device::LaserDistance>& sample) noexcept;

    bool readMotor(
        MotorSlot slot,
        messaging::StateSample<device::MotorState>& sample) const noexcept;

    bool readImu(
        messaging::StateSample<device::ImuState>& sample) const noexcept;

    bool readLaser(
        messaging::StateSample<device::LaserDistance>& sample) const noexcept;

private:
    std::array<
        messaging::LatestValue<
            messaging::StateSample<device::MotorState>>,
        motor_count> motors_{};

    messaging::LatestValue<
        messaging::StateSample<device::ImuState>> imu_{};

    messaging::LatestValue<
        messaging::StateSample<device::LaserDistance>> laser_{};
};

} // namespace robot
```

### telemetry_hub.cpp

```cpp
#include "robot/telemetry/telemetry_hub.hpp"

namespace robot {

bool TelemetryHub::init() noexcept {
    for (auto& motor : motors_) {
        if (!motor.init()) {
            return false;
        }
    }

    return imu_.init() &&
           laser_.init();
}

bool TelemetryHub::publishMotor(
    MotorSlot slot,
    const messaging::StateSample<device::MotorState>& sample) noexcept {

    const std::size_t index = toIndex(slot);

    if (index >= motor_count) {
        return false;
    }

    return motors_[index].publish(sample);
}

bool TelemetryHub::publishImu(
    const messaging::StateSample<device::ImuState>& sample) noexcept {
    return imu_.publish(sample);
}

bool TelemetryHub::publishLaser(
    const messaging::StateSample<device::LaserDistance>& sample) noexcept {
    return laser_.publish(sample);
}

bool TelemetryHub::readMotor(
    MotorSlot slot,
    messaging::StateSample<device::MotorState>& sample) const noexcept {

    const std::size_t index = toIndex(slot);

    if (index >= motor_count) {
        return false;
    }

    return motors_[index].read(sample);
}

bool TelemetryHub::readImu(
    messaging::StateSample<device::ImuState>& sample) const noexcept {
    return imu_.read(sample);
}

bool TelemetryHub::readLaser(
    messaging::StateSample<device::LaserDistance>& sample) const noexcept {
    return laser_.read(sample);
}

} // namespace robot
```

跨任务时禁止这样读取：

```cpp
robot_.topics().imu_state.read(sample);
```

必须改成：

```cpp
telemetry_.readImu(sample);
```

`StateTopic`只在拥有它的任务内部访问。

## 七、FreeRTOS入口接口

新增：

```text
app/rtos_entry.h
app/rtos_entry.cpp
```

### rtos_entry.h

```c
#pragma once

#include <stdint.h>

#ifdef __cplusplus
#include "FreeRTOS.h"
#include "task.h"

extern "C" {
#endif

void AppRtos_Init(void);

void AppRtos_ControlTask(void);
void AppRtos_SensorTask(void);
void AppRtos_LinkTask(void);
void AppRtos_DiagnosticsTask(void);

void AppRtos_ControlTickFromIsr(void);
void AppRtos_NotifySensorFromIsr(uint32_t flags);
void AppRtos_NotifyLinkFromIsr(uint32_t flags);

uint32_t AppRtos_ControlMissedTicks(void);
uint32_t AppRtos_ControlStackHighWaterMark(void);
uint32_t AppRtos_SensorStackHighWaterMark(void);
uint32_t AppRtos_LinkStackHighWaterMark(void);

#ifdef __cplusplus
}
#endif
```

### rtos_entry.cpp

```cpp
#include "app/rtos_entry.h"

#include "FreeRTOS.h"
#include "task.h"

#include "app/app_entry.h"
#include "app/app.hpp"
#include "platform/stm32/timebase.hpp"
#include "tim.h"

#include "stm32h7xx.h"

#include <atomic>
#include <cstdint>

namespace {

std::atomic<TaskHandle_t> control_task{nullptr};
std::atomic<TaskHandle_t> sensor_task{nullptr};
std::atomic<TaskHandle_t> link_task{nullptr};

std::atomic<std::uint32_t> control_missed_ticks{0U};

constexpr std::uint32_t sensor_spi_event =
    1UL << 0U;

constexpr std::uint32_t sensor_i2c_event =
    1UL << 1U;

constexpr std::uint32_t sensor_uart_event =
    1UL << 2U;

constexpr std::uint32_t link_rx_event =
    1UL << 0U;

constexpr std::uint32_t link_tx_event =
    1UL << 1U;

void initDwtCycleCounter() noexcept {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void notifyTaskFromIsr(
    std::atomic<TaskHandle_t>& destination,
    std::uint32_t flags) noexcept {

    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        return;
    }

    const TaskHandle_t task =
        destination.load(std::memory_order_acquire);

    if (task == nullptr) {
        return;
    }

    BaseType_t higher_priority_woken = pdFALSE;

    (void)xTaskNotifyFromISR(
        task,
        flags,
        eSetBits,
        &higher_priority_woken);

    portYIELD_FROM_ISR(higher_priority_woken);
}

} // namespace

extern "C" void AppRtos_Init(void) {
    configASSERT(App_Init());
    configASSERT(app::instance().initRtosObjects());
}

extern "C" void AppRtos_ControlTask(void) {
    control_task.store(
        xTaskGetCurrentTaskHandle(),
        std::memory_order_release);

    initDwtCycleCounter();

    // 先登记任务句柄，再启动 TIM7，避免首个中断找不到接收者。
    configASSERT(HAL_TIM_Base_Start_IT(&htim7) == HAL_OK);

    for (;;) {
        const std::uint32_t releases =
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (releases > 1U) {
            control_missed_ticks.fetch_add(
                releases - 1U,
                std::memory_order_relaxed);
        }

        app::instance().controlTick(
            platform::nowMs());
    }
}

extern "C" void AppRtos_SensorTask(void) {
    sensor_task.store(
        xTaskGetCurrentTaskHandle(),
        std::memory_order_release);

    for (;;) {
        std::uint32_t events = 0U;

        (void)xTaskNotifyWait(
            0U,
            UINT32_MAX,
            &events,
            pdMS_TO_TICKS(1U));

        app::instance().sensorStep(
            platform::nowMs(),
            events);
    }
}

extern "C" void AppRtos_LinkTask(void) {
    link_task.store(
        xTaskGetCurrentTaskHandle(),
        std::memory_order_release);

    for (;;) {
        std::uint32_t events = 0U;

        (void)xTaskNotifyWait(
            0U,
            UINT32_MAX,
            &events,
            pdMS_TO_TICKS(1U));

        app::instance().linkStep(
            platform::nowMs(),
            events);
    }
}

extern "C" void AppRtos_DiagnosticsTask(void) {
    for (;;) {
        app::instance().diagnosticsStep();

        vTaskDelay(pdMS_TO_TICKS(100U));
    }
}

extern "C" void AppRtos_ControlTickFromIsr(void) {
    const TaskHandle_t task =
        control_task.load(std::memory_order_acquire);

    if (task == nullptr) {
        return;
    }

    BaseType_t higher_priority_woken = pdFALSE;

    vTaskNotifyGiveFromISR(
        task,
        &higher_priority_woken);

    portYIELD_FROM_ISR(higher_priority_woken);
}

extern "C" void AppRtos_NotifySensorFromIsr(
    uint32_t flags) {
    notifyTaskFromIsr(
        sensor_task,
        flags);
}

extern "C" void AppRtos_NotifyLinkFromIsr(
    uint32_t flags) {
    notifyTaskFromIsr(
        link_task,
        flags);
}

extern "C" uint32_t AppRtos_ControlMissedTicks(void) {
    return control_missed_ticks.load(
        std::memory_order_relaxed);
}

extern "C" uint32_t AppRtos_ControlStackHighWaterMark(void) {
    const TaskHandle_t task =
        control_task.load(std::memory_order_acquire);

    if (task == nullptr) {
        return 0U;
    }

    return static_cast<uint32_t>(
        uxTaskGetStackHighWaterMark(task));
}

extern "C" uint32_t AppRtos_SensorStackHighWaterMark(void) {
    const TaskHandle_t task =
        sensor_task.load(std::memory_order_acquire);

    if (task == nullptr) {
        return 0U;
    }

    return static_cast<uint32_t>(
        uxTaskGetStackHighWaterMark(task));
}

extern "C" uint32_t AppRtos_LinkStackHighWaterMark(void) {
    const TaskHandle_t task =
        link_task.load(std::memory_order_acquire);

    if (task == nullptr) {
        return 0U;
    }

    return static_cast<uint32_t>(
        uxTaskGetStackHighWaterMark(task));
}
```

这里控制任务不会补做错过的周期：

```text
如果一次收到3个TIM7通知
    → 只执行一次控制
    → control_missed_ticks += 2
```

这样不会因为任务短暂延迟而连续发送三轮过期控制命令。

## 八、CubeMX生成的freertos.c

CubeMX生成的 `freertos.c` 中，增加静态任务内存：

```c
#include "cmsis_os2.h"
#include "app/rtos_entry.h"

static StaticTask_t control_tcb;
static StackType_t control_stack[2048];

static StaticTask_t sensor_tcb;
static StackType_t sensor_stack[1536];

static StaticTask_t link_tcb;
static StackType_t link_stack[1536];

static StaticTask_t diagnostics_tcb;
static StackType_t diagnostics_stack[1024];

static const osThreadAttr_t control_attributes = {
    .name = "controlTask",
    .attr_bits = 0U,
    .cb_mem = &control_tcb,
    .cb_size = sizeof(control_tcb),
    .stack_mem = control_stack,
    .stack_size = sizeof(control_stack),
    .priority = osPriorityRealtime,
};

static const osThreadAttr_t sensor_attributes = {
    .name = "sensorTask",
    .attr_bits = 0U,
    .cb_mem = &sensor_tcb,
    .cb_size = sizeof(sensor_tcb),
    .stack_mem = sensor_stack,
    .stack_size = sizeof(sensor_stack),
    .priority = osPriorityHigh,
};

static const osThreadAttr_t link_attributes = {
    .name = "linkTask",
    .attr_bits = 0U,
    .cb_mem = &link_tcb,
    .cb_size = sizeof(link_tcb),
    .stack_mem = link_stack,
    .stack_size = sizeof(link_stack),
    .priority = osPriorityAboveNormal,
};

static const osThreadAttr_t diagnostics_attributes = {
    .name = "diagnosticsTask",
    .attr_bits = 0U,
    .cb_mem = &diagnostics_tcb,
    .cb_size = sizeof(diagnostics_tcb),
    .stack_mem = diagnostics_stack,
    .stack_size = sizeof(diagnostics_stack),
    .priority = osPriorityLow,
};

void StartControlTask(void* argument) {
    (void)argument;
    AppRtos_ControlTask();
}

void StartSensorTask(void* argument) {
    (void)argument;
    AppRtos_SensorTask();
}

void StartLinkTask(void* argument) {
    (void)argument;
    AppRtos_LinkTask();
}

void StartDiagnosticsTask(void* argument) {
    (void)argument;
    AppRtos_DiagnosticsTask();
}

void MX_FREERTOS_Init(void) {
    AppRtos_Init();

    configASSERT(
        osThreadNew(
            StartControlTask,
            NULL,
            &control_attributes) != NULL);

    configASSERT(
        osThreadNew(
            StartSensorTask,
            NULL,
            &sensor_attributes) != NULL);

    configASSERT(
        osThreadNew(
            StartLinkTask,
            NULL,
            &link_attributes) != NULL);

    configASSERT(
        osThreadNew(
            StartDiagnosticsTask,
            NULL,
            &diagnostics_attributes) != NULL);
}
```

`main.c` 的启动顺序改为：

```c
int main(void)
{
    MPU_Config();

    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM7_Init();
    MX_SPI2_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    MX_FDCAN3_Init();
    MX_I2C2_Init();
    MX_USART10_UART_Init();
    MX_USB_DEVICE_Init();

    osKernelInitialize();

    MX_FREERTOS_Init();

    osKernelStart();

    for (;;) {
    }
}
```

原来的：

```c
if (!App_Init()) {
    Error_Handler();
}

while (1) {
    App_Process();
}
```

删除。

## 九、TIM6/TIM7中断与控制节拍

TIM6 和 TIM7 必须共用一个 HAL 回调。将下面的实现放在
`stm32h7xx_hal_timebase_tim.c`，不要在 `app/interrupt_bridge.cpp` 中再次定义
`HAL_TIM_PeriodElapsedCallback()`：

```c
#include "stm32h7xx_hal.h"
#include "app/rtos_entry.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if (htim == NULL) {
        return;
    }

    if (htim->Instance == TIM6) {
        HAL_IncTick();
        return;
    }

    if (htim->Instance == TIM7) {
        AppRtos_ControlTickFromIsr();
        return;
    }
}
```

两个中断处理函数保持 CubeMX 的标准形式：

```c
void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&TimHandle);
}

void TIM7_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim7);
}
```

`TimHandle` 使用 HAL 时基文件中 TIM6 的句柄名称；如果工程生成的名称为
`htim6`，应在此处使用实际名称。TIM6 分支不能调用
`vTaskNotifyGiveFromISR()`，TIM7 分支才负责唤醒 `ControlTask`。

## 十、SPI、I2C、UART中断通知

中断回调必须先更新原有总线对象，再通知任务。

### SPI

```cpp
extern "C" void HAL_SPI_TxRxCpltCallback(
    SPI_HandleTypeDef* hspi) {

    if (hspi == nullptr) {
        return;
    }

    app::instance().onSpiTxRxCompleteInterrupt(*hspi);

    AppRtos_NotifySensorFromIsr(
        1UL << 0U);
}

extern "C" void HAL_SPI_ErrorCallback(
    SPI_HandleTypeDef* hspi) {

    if (hspi == nullptr) {
        return;
    }

    app::instance().onSpiErrorInterrupt(*hspi);

    AppRtos_NotifySensorFromIsr(
        1UL << 0U);
}

extern "C" void HAL_SPI_AbortCpltCallback(
    SPI_HandleTypeDef* hspi) {

    if (hspi == nullptr) {
        return;
    }

    app::instance().onSpiAbortCompleteInterrupt(*hspi);

    AppRtos_NotifySensorFromIsr(
        1UL << 0U);
}
```

### I2C

```cpp
extern "C" void HAL_I2C_MasterTxCpltCallback(
    I2C_HandleTypeDef* hi2c) {

    if (hi2c == nullptr) {
        return;
    }

    app::instance().onI2cTransferCompleteInterrupt(*hi2c);

    AppRtos_NotifySensorFromIsr(
        1UL << 1U);
}

extern "C" void HAL_I2C_MasterRxCpltCallback(
    I2C_HandleTypeDef* hi2c) {

    if (hi2c == nullptr) {
        return;
    }

    app::instance().onI2cTransferCompleteInterrupt(*hi2c);

    AppRtos_NotifySensorFromIsr(
        1UL << 1U);
}

extern "C" void HAL_I2C_MemTxCpltCallback(
    I2C_HandleTypeDef* hi2c) {

    if (hi2c == nullptr) {
        return;
    }

    app::instance().onI2cTransferCompleteInterrupt(*hi2c);

    AppRtos_NotifySensorFromIsr(
        1UL << 1U);
}

extern "C" void HAL_I2C_MemRxCpltCallback(
    I2C_HandleTypeDef* hi2c) {

    if (hi2c == nullptr) {
        return;
    }

    app::instance().onI2cTransferCompleteInterrupt(*hi2c);

    AppRtos_NotifySensorFromIsr(
        1UL << 1U);
}

extern "C" void HAL_I2C_ErrorCallback(
    I2C_HandleTypeDef* hi2c) {

    if (hi2c == nullptr) {
        return;
    }

    app::instance().onI2cErrorInterrupt(*hi2c);

    AppRtos_NotifySensorFromIsr(
        1UL << 1U);
}
```

### UART

```cpp
extern "C" void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef* huart,
    uint16_t size) {

    if (huart == nullptr) {
        return;
    }

    app::instance().onUartRxEventInterrupt(
        *huart,
        size);

    AppRtos_NotifySensorFromIsr(
        1UL << 2U);
}

extern "C" void HAL_UART_ErrorCallback(
    UART_HandleTypeDef* huart) {

    if (huart == nullptr) {
        return;
    }

    const uint32_t error =
        HAL_UART_GetError(huart);

    app::instance().onUartErrorInterrupt(
        *huart,
        error);

    AppRtos_NotifySensorFromIsr(
        1UL << 2U);
}
```

### USB接收

```cpp
extern "C" size_t AppUsb_OnReceiveFromIsr(
    uint8_t* data,
    size_t size) {

    const size_t accepted =
        app::instance().onUsbCdcReceiveFromIsr(
            data,
            size);

    AppRtos_NotifyLinkFromIsr(
        1UL << 0U);

    return accepted;
}
```

### USB发送完成

```cpp
extern "C" void AppUsb_OnTransmitCompleteFromIsr(void) {
    app::instance().onUsbCdcTransmitCompleteFromIsr();

    AppRtos_NotifyLinkFromIsr(
        1UL << 1U);
}
```

## 十一、App类需要增加的接口

在 `app/app.hpp` 中增加：

```cpp
#include "robot/control/control_input_hub.hpp"
#include "robot/telemetry/telemetry_hub.hpp"

class App final {
public:
    bool initRtosObjects() noexcept;

    void controlTick(std::uint32_t now_ms) noexcept;

    void sensorStep(
        std::uint32_t now_ms,
        std::uint32_t events) noexcept;

    void linkStep(
        std::uint32_t now_ms,
        std::uint32_t events) noexcept;

    void diagnosticsStep() noexcept;

    robot::ControlInputHub& controlInputs() noexcept {
        return control_inputs_;
    }

    robot::TelemetryHub& telemetry() noexcept {
        return telemetry_;
    }

private:
    robot::ControlInputHub control_inputs_{};
    robot::TelemetryHub telemetry_{};

    std::atomic<std::uint32_t> control_execution_max_us_{0U};
    std::atomic<std::uint32_t> sensor_execution_max_us_{0U};
    std::atomic<std::uint32_t> link_execution_max_us_{0U};
};
```

## 十二、App::initRtosObjects

```cpp
bool App::initRtosObjects() noexcept {
    return control_inputs_.init() &&
           telemetry_.init();
}
```

`AppRtos_Init()` 必须在创建任务前调用，并保留原有硬件初始化。完整实现沿用
第七节中的 `AppRtos_Init()`，不要在其他文件再次定义该函数。

`App_Init()` 中的 RTT、UART、Robot、BMI088、MTL1 和电机输出初始化可以继续
保留。调度器启动后，任务只执行各自的 Domain 步进函数。

## 十三、ControlTask执行逻辑

新增或改造 `App::controlTick()`：

```cpp
void App::controlTick(
    std::uint32_t now_ms) noexcept {

    const std::uint32_t start_cycles =
        DWT->CYCCNT;

    robot_.processCanRx();

    robot::ControlInputSnapshot inputs{};

    control_inputs_.snapshot(inputs);

    robot_.processControl(
        now_ms,
        inputs);

    robot_.processMotorTx(
        now_ms);

    robot_.publishMotorTelemetry(
        telemetry_);

    const std::uint32_t elapsed_cycles =
        DWT->CYCCNT - start_cycles;

    const std::uint32_t elapsed_us =
        elapsed_cycles / (SystemCoreClock / 1000000U);

    std::uint32_t previous =
        control_execution_max_us_.load(
            std::memory_order_relaxed);

    while (elapsed_us > previous &&
           !control_execution_max_us_.compare_exchange_weak(
               previous,
               elapsed_us,
               std::memory_order_relaxed)) {
    }
}
```

`initDwtCycleCounter()` 在 `rtos_entry.cpp` 中只定义一次，并在
`AppRtos_ControlTask()` 登记任务句柄后调用。这样控制、传感器和链路任务都能
使用同一套 DWT 周期计数器统计执行时间。

## 十四、Robot中的命令仲裁

目前 `HostLink`直接写：

```cpp
route->command_topic->publish(...)
```

重构后，`HostLink`只能写 `ControlInputHub`：

```cpp
control_inputs_.publishMotor(
    route->slot,
    command,
    now_ms);
```

在 `Robot`中增加：

```cpp
void Robot::processControl(
    std::uint32_t now_ms,
    const ControlInputSnapshot& inputs) noexcept {

    if (inputs.chassis_valid) {
        topics_.chassis.vel_cmd.publish(
            inputs.chassis.value,
            inputs.chassis.timestamp_ms);
    } else {
        topics_.chassis.vel_cmd.invalidate();
    }

    for (std::size_t i = 0U; i < motor_count; ++i) {
        if (!inputs.motor_valid[i]) {
            continue;
        }

        const auto& sample =
            inputs.motors[i];

        switch (static_cast<MotorSlot>(i)) {
        case MotorSlot::left_front:
            topics_.chassis.left_front.command.publish(
                sample.value,
                sample.timestamp_ms);
            break;

        case MotorSlot::right_front:
            topics_.chassis.right_front.command.publish(
                sample.value,
                sample.timestamp_ms);
            break;

        case MotorSlot::right_back:
            topics_.chassis.right_back.command.publish(
                sample.value,
                sample.timestamp_ms);
            break;

        case MotorSlot::left_back:
            topics_.chassis.left_back.command.publish(
                sample.value,
                sample.timestamp_ms);
            break;

        case MotorSlot::dm4310:
            topics_.dm4310.command.publish(
                sample.value,
                sample.timestamp_ms);
            break;

        case MotorSlot::rs01:
            topics_.rs01.command.publish(
                sample.value,
                sample.timestamp_ms);
            break;

        case MotorSlot::count:
            break;
        }
    }

    chassis_controller_.process(now_ms);

    const std::uint8_t direct_mask =
        directWheelMask(
            inputs,
            now_ms);

    for (std::size_t i = 0U; i < wheel_vel_controllers_.size(); ++i) {
        const std::uint8_t bit =
            static_cast<std::uint8_t>(1U << i);

        if ((direct_mask & bit) != 0U) {
            continue;
        }

        wheel_vel_controllers_[i].process(now_ms);
    }
}
```

直控掩码：

```cpp
std::uint8_t Robot::directWheelMask(
    const ControlInputSnapshot& inputs,
    std::uint32_t now_ms) const noexcept {

    std::uint8_t mask = 0U;

    for (std::size_t i = 0U; i < 4U; ++i) {
        if (!inputs.motor_valid[i]) {
            continue;
        }

        const auto& sample =
            inputs.motors[i];

        const bool fresh =
            static_cast<std::uint32_t>(
                now_ms - sample.timestamp_ms) <= 100U;

        if (!fresh) {
            continue;
        }

        if (sample.value.mode ==
            device::MotorCommandMode::Torque) {

            mask |= static_cast<std::uint8_t>(
                1U << i);
        }
    }

    return mask;
}
```

这样，直控和速度环都只在 `ControlTask` 中执行，不再依赖两个任务的执行顺序。

发布回 `CommandTopic` 时必须继续使用样本里的 `timestamp_ms`，不能改成
`now_ms`。命令在 USB 接收队列中等待的时间必须计入 100 ms 有效期，否则会把
已经等待的旧命令重新标记为刚收到，错误地延长控制权限。

`HostLink::wheelDirectMask()` 删除。

## 十五、SensorTask执行逻辑

```cpp
void App::sensorStep(
    std::uint32_t now_ms,
    std::uint32_t events) noexcept {

    (void)events;

    const std::uint32_t start_cycles =
        DWT->CYCCNT;

    /*
     * 第一轮：
     *   收尾DMA
     *   推进设备状态机
     *
     * 第二轮：
     *   立即启动设备刚刚提交的下一笔DMA
     *
     * 防止DMA完成后必须再等一个RTOS tick。
     */
    for (std::size_t pass = 0U; pass < 2U; ++pass) {
        spi2_.process(now_ms);
        i2c2_.process(now_ms);
        uart10_.process(now_ms);
        robot_.processDevices(now_ms);
    }

    robot_.publishSensorTelemetry(
        telemetry_);

    const std::uint32_t elapsed_cycles =
        DWT->CYCCNT - start_cycles;

    const std::uint32_t elapsed_us =
        elapsed_cycles / (SystemCoreClock / 1000000U);

    std::uint32_t previous =
        sensor_execution_max_us_.load(
            std::memory_order_relaxed);

    while (elapsed_us > previous &&
           !sensor_execution_max_us_.compare_exchange_weak(
               previous,
               elapsed_us,
               std::memory_order_relaxed)) {
    }
}
```

`robot_.publishSensorTelemetry()`：

```cpp
void Robot::publishSensorTelemetry(
    TelemetryHub& telemetry) noexcept {

    messaging::StateSample<device::ImuState> imu{};

    if (topics_.imu_state.read(imu)) {
        telemetry.publishImu(imu);
    }

    messaging::StateSample<device::LaserDistance> laser{};

    if (topics_.mtl1_distance.read(laser)) {
        telemetry.publishLaser(laser);
    }
}
```

BMI088的采样状态机仍然由 `Bmi088::process()`推进，不在ISR中解析寄存器数据。

## 十六、LinkTask执行逻辑

HostLink 的路由表只保存协议地址和逻辑槽位，不保存跨任务使用的
`CommandTopic*` 或 `StateTopic*`。这些 Topic 只能由 `ControlTask` 访问：

```cpp
struct MotorRoute {
    protocol::MessageId id;
    std::uint8_t can_bus;
    std::uint16_t bus_id;
    std::uint8_t expected_motor_type;
    MotorSlot slot;
};

using MotorRouteTable =
    std::array<MotorRoute, motor_count>;

inline const MotorRoute* findMotorRouteBySlot(
    const MotorRouteTable& routes,
    MotorSlot slot) noexcept {

    for (const MotorRoute& route : routes) {
        if (route.slot == slot) {
            return &route;
        }
    }

    return nullptr;
}
```

RX 仍按 `(MessageId, can_bus, bus_id)` 查找路由；TX 反查则使用
`findMotorRouteBySlot()`，从 `TelemetryHub` 读取状态后再编码发送。

```cpp
void App::linkStep(
    std::uint32_t now_ms,
    std::uint32_t events) noexcept {

    (void)events;

    const std::uint32_t start_cycles =
        DWT->CYCCNT;

    /*
     * 先处理已经完成的USB发送，
     * 再解析下行命令，
     * 再组装新的上行遥测，
     * 最后把当前填满的缓冲提交给USB。
     */
    usb_cdc_.processTx();

    host_link_.processRx(
        now_ms);

    host_link_.processTx(
        now_ms,
        telemetry_);

    usb_cdc_.processTx();

    const std::uint32_t elapsed_cycles =
        DWT->CYCCNT - start_cycles;

    const std::uint32_t elapsed_us =
        elapsed_cycles / (SystemCoreClock / 1000000U);

    std::uint32_t previous =
        link_execution_max_us_.load(
            std::memory_order_relaxed);

    while (elapsed_us > previous &&
           !link_execution_max_us_.compare_exchange_weak(
               previous,
               elapsed_us,
               std::memory_order_relaxed)) {
    }
}
```

`HostLink`构造函数改为：

```cpp
HostLink(
    platform::UsbCdc& usb,
    robot::ControlInputHub& inputs,
    const robot::TelemetryHub& telemetry) noexcept;
```

成员改为：

```cpp
platform::UsbCdc& usb_;
robot::ControlInputHub& inputs_;
const robot::TelemetryHub& telemetry_;
```

下行底盘命令：

```cpp
inputs_.publishChassis(
    ChassisVelCmd{
        .vx_m_s = wire.vx_m_s,
        .vy_m_s = wire.vy_m_s,
        .omega_rad_s = wire.omega_rad_s
    },
    now_ms);
```

下行电机命令：

```cpp
inputs_.publishMotor(
    route->slot,
    device::MotorCommand{
        .mode = static_cast<
            device::MotorCommandMode>(wire.mode),
        .pos_rad = wire.pos_rad,
        .vel_rad_s = wire.vel_rad_s,
        .torque_nm = wire.torque_nm,
        .kp = wire.kp,
        .kd = wire.kd
    },
    now_ms);
```

## 十七、USB上行遥测

`HostLink::processTx()`签名改为：

```cpp
void HostLink::processTx(
    std::uint32_t now_ms,
    const TelemetryHub& telemetry) noexcept;
```

电机状态发送：

```cpp
void HostLink::emitMotorState(
    HostLink& self,
    const TelemetryHub& telemetry,
    std::uint32_t now_ms) noexcept {

    (void)now_ms;

    constexpr std::array<MotorSlot, 6U> slots{
        MotorSlot::left_front,
        MotorSlot::right_front,
        MotorSlot::right_back,
        MotorSlot::left_back,
        MotorSlot::dm4310,
        MotorSlot::rs01
    };

    for (const MotorSlot slot : slots) {
        messaging::StateSample<device::MotorState> sample{};

        if (!telemetry.readMotor(slot, sample)) {
            continue;
        }

        const MotorRoute* route =
            findMotorRouteBySlot(
                self.routes_,
                slot);

        if (route == nullptr) {
            continue;
        }

        const protocol::MotorStateWire wire{
            .can_bus = route->can_bus,
            .bus_id = route->bus_id,
            .pos_rad = sample.value.pos_rad,
            .vel_rad_s = sample.value.vel_rad_s,
            .torque_nm = sample.value.torque_nm,
            .temperature_c = sample.value.temperature_c,
            .fault_code = sample.value.fault_code
        };

        std::uint8_t payload[
            sizeof(protocol::MotorStateWire)]{};

        std::size_t written = 0U;

        if (!protocol::encode(
                wire,
                payload,
                sizeof(payload),
                written)) {
            bump(self.counters_.tx_dropped);
            continue;
        }

        self.sendFrame(
            protocol::MessageId::motor_state,
            payload,
            written);
    }
}
```

IMU发送：

```cpp
void HostLink::emitImuState(
    HostLink& self,
    const TelemetryHub& telemetry,
    std::uint32_t now_ms) noexcept {

    (void)now_ms;

    messaging::StateSample<device::ImuState> sample{};

    if (!telemetry.readImu(sample)) {
        return;
    }

    const protocol::ImuStateWire wire{
        .accel_x_m_s2 = sample.value.accel_m_s2[0],
        .accel_y_m_s2 = sample.value.accel_m_s2[1],
        .accel_z_m_s2 = sample.value.accel_m_s2[2],
        .gyro_x_rad_s = sample.value.gyro_rad_s[0],
        .gyro_y_rad_s = sample.value.gyro_rad_s[1],
        .gyro_z_rad_s = sample.value.gyro_rad_s[2],
        .fault_code = 0U
    };

    std::uint8_t payload[
        sizeof(protocol::ImuStateWire)]{};

    std::size_t written = 0U;

    if (!protocol::encode(
            wire,
            payload,
            sizeof(payload),
            written)) {
        bump(self.counters_.tx_dropped);
        return;
    }

    self.sendFrame(
        protocol::MessageId::imu_state,
        payload,
        written);
}
```

发送周期继续保持：

```text
激光距离：50 Hz
电机状态：100 Hz
IMU状态：200 Hz
链路统计：2 Hz
```

USB断开、DTR未置位、发送缓冲满时，只增加：

```cpp
tx_dropped
```

不能阻塞 `ControlTask`。

## 十八、DiagnosticsTask

```cpp
void App::diagnosticsStep() noexcept {
    const std::uint32_t control_max_us =
        control_execution_max_us_.load(
            std::memory_order_relaxed);

    const std::uint32_t sensor_max_us =
        sensor_execution_max_us_.load(
            std::memory_order_relaxed);

    const std::uint32_t link_max_us =
        link_execution_max_us_.load(
            std::memory_order_relaxed);

    const std::uint32_t missed =
        AppRtos_ControlMissedTicks();

    LOG_INFO(
        "RTOS control=%lu us sensor=%lu us "
        "link=%lu us missed=%lu",
        static_cast<unsigned long>(control_max_us),
        static_cast<unsigned long>(sensor_max_us),
        static_cast<unsigned long>(link_max_us),
        static_cast<unsigned long>(missed));

    const std::uint32_t control_stack =
        AppRtos_ControlStackHighWaterMark();

    const std::uint32_t sensor_stack =
        AppRtos_SensorStackHighWaterMark();

    const std::uint32_t link_stack =
        AppRtos_LinkStackHighWaterMark();

    LOG_INFO(
        "stack control=%lu sensor=%lu link=%lu",
        static_cast<unsigned long>(control_stack),
        static_cast<unsigned long>(sensor_stack),
        static_cast<unsigned long>(link_stack));
}
```

任务句柄只保存在 `rtos_entry.cpp`，通过 `rtos_entry.h` 暴露统计查询函数；
`DiagnosticsTask` 不直接访问未声明的任务句柄。`uxTaskGetStackHighWaterMark()`
返回的单位是字（`StackType_t`），验收时按各任务实际分配的栈容量换算剩余比例。

RTT写入只能发生在 `DiagnosticsTask`，不要在 `ControlTask`中直接执行浮点格式化。

## 十九、CAN接收时间

修改 `platform/can/can_types.hpp`：

```cpp
struct Frame {
    std::uint32_t id{0U};
    IdFormat id_format{IdFormat::Standard};
    FrameKind kind{FrameKind::Data};
    std::uint8_t length{0U};
    std::array<std::uint8_t, 8U> data{};
    std::uint32_t received_at_ms{0U};
};
```

修改 `CanBus::onRxFifo0Interrupt()`：

```cpp
can::Frame frame{};

frame.id = header.Identifier;
frame.data = payload;
frame.received_at_ms = HAL_GetTick();
```

电机驱动发布状态时：

```cpp
state_topic_.publish(
    state,
    frame.received_at_ms);
```

不要在控制任务处理队列时重新使用当前时间覆盖接收时间。

这样可以区分：

```text
反馈真正产生的时间
反馈在软件队列中等待的时间
控制任务读取反馈的时间
```

## 二十、Idle Hook

```c
void vApplicationIdleHook(void)
{
    __DSB();
    __WFI();
    __ISB();
}
```

当前主循环会一直运行：

```text
while(1) {
    App_Process();
}
```

重构后没有任务需要运行时，Idle Task可以进入低功耗等待。

## 二十一、FreeRTOS静态Idle和Timer任务内存

如果CubeMX没有自动生成，增加：

```c
#if (configSUPPORT_STATIC_ALLOCATION == 1)

void vApplicationGetIdleTaskMemory(
    StaticTask_t** tcb,
    StackType_t** stack,
    uint32_t* size)
{
    static StaticTask_t idle_tcb;
    static StackType_t idle_stack[
        configMINIMAL_STACK_SIZE];

    *tcb = &idle_tcb;
    *stack = idle_stack;
    *size = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(
    StaticTask_t** tcb,
    StackType_t** stack,
    uint32_t* size)
{
    static StaticTask_t timer_tcb;
    static StackType_t timer_stack[
        configTIMER_TASK_STACK_DEPTH];

    *tcb = &timer_tcb;
    *stack = timer_stack;
    *size = configTIMER_TASK_STACK_DEPTH;
}

#endif
```

## 二十二、xmake注意事项

CubeMX重新生成Makefile后，确认以下源文件进入xmake：

```text
Middlewares/Third_Party/FreeRTOS/Source/tasks.c
Middlewares/Third_Party/FreeRTOS/Source/queue.c
Middlewares/Third_Party/FreeRTOS/Source/list.c
Middlewares/Third_Party/FreeRTOS/Source/timers.c
Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c
Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1/port.c
app/rtos_entry.cpp
```

只允许编译一个移植层：

```text
portable/GCC/ARM_CM7/r0p1/port.c
```

不能同时加入：

```text
ARM_CM4F/port.c
ARM_CM7/r0p1/port.c
```

如果使用静态分配，不加入：

```text
portable/MemMang/heap_1.c
portable/MemMang/heap_2.c
portable/MemMang/heap_4.c
portable/MemMang/heap_5.c
```

xmake中可以用类似逻辑过滤：

```lua
if fullpath:find("/portable/MemMang/heap_", 1, true) then
    return
end
```

FreeRTOS源码如果受到严格 `-Werror -pedantic-errors` 影响，为FreeRTOS源文件单独关闭相关告警，不要修改业务代码的告警等级。

## 二十三、调用关系

启动：

```text
main()
  → HAL_Init()
  → SystemClock_Config()
  → MX_GPIO_Init()
  → MX_DMA_Init()
  → MX_TIM7_Init()
  → MX_SPI2_Init()
  → MX_FDCANx_Init()
  → MX_I2C2_Init()
  → MX_USART10_UART_Init()
  → MX_USB_DEVICE_Init()
  → osKernelInitialize()
  → MX_FREERTOS_Init()
      → AppRtos_Init()
          → App_Init()
          → ControlInputHub::init()
          → TelemetryHub::init()
      → 创建四个静态任务
  → osKernelStart()
```

控制：

```text
TIM7_IRQHandler()
  → HAL_TIM_IRQHandler()
  → HAL_TIM_PeriodElapsedCallback()
  → AppRtos_ControlTickFromIsr()
  → vTaskNotifyGiveFromISR()
  → ControlTask
  → App::controlTick()
  → Robot::processCanRx()
  → ControlInputHub::snapshot()
  → Robot::processControl()
  → ChassisController::process()
  → WheelVelController::process()
  → Robot::processMotorTx()
  → CanBus::send()
  → TelemetryHub::publishMotor()
```

传感器：

```text
SPI/I2C/UART DMA中断
  → App::onXxxInterrupt()
  → SpiBus/I2cBus/UartPort记录事件
  → AppRtos_NotifySensorFromIsr()
  → SensorTask
  → SpiBus::process()
  → I2cBus::process()
  → UartPort::process()
  → Bmi088::process()
  → MTL1::process()
  → TelemetryHub::publishImu()
  → TelemetryHub::publishLaser()
```

USB下行：

```text
USB OUT
  → CDC_Receive_HS()
  → AppUsb_OnReceiveFromIsr()
  → UsbCdc::onReceiveFromIsr()
  → LinkTask
  → HostLink::processRx()
  → COBS解码
  → CRC检查
  → 字段检查
  → ControlInputHub::publishChassis()
  → ControlInputHub::publishMotor()
```

USB上行：

```text
ControlTask/SensorTask
  → TelemetryHub::publish...
  → LinkTask
  → HostLink::processTx()
  → StreamEncoder
  → UsbCdc::appendTx()
  → UsbCdc::processTx()
  → CDC_Transmit_HS()
  → USB IN
  → TX Complete ISR
  → AppRtos_NotifyLinkFromIsr()
```

## 二十四、重构前后的实际优势

| 场景 | 重构前 | 重构后 |
|---|---|---|
| USB接收突发 | USB解析会延迟后续控制 | LinkTask可被ControlTask抢占 |
| USB上行编码 | 与PID共用主循环时间 | 独立LinkTask执行 |
| RTT浮点日志 | 直接占用主循环 | DiagnosticsTask低优先级执行 |
| BMI088 DMA完成 | 依赖主循环再次轮询 | DMA完成通知立即唤醒SensorTask |
| USB发送阻塞 | 可能影响控制循环 | 只丢遥测，不阻塞控制 |
| 直控/速度环 | 依赖HostLink和控制器调用顺序 | ControlTask统一仲裁 |
| 多控制源扩展 | 需要继续增加跳过掩码 | 所有输入进入ControlInputHub |
| CAN反馈年龄 | 可能按解析时刻判断新鲜度 | 使用实际接收时间 |
| CPU空闲 | 主循环持续忙等 | Idle Task进入WFI |
| 故障定位 | 只有零散计数 | 有任务执行时间、丢帧、积压和栈余量 |
| 数据一致性 | 普通Topic不适合跨任务读取 | 跨任务只通过LatestValue快照 |
| 控制最坏延迟 | 受所有业务逻辑总和影响 | 只受ControlTask及高优先级ISR影响 |

最明显的收益不是平均执行速度变快，而是：

```text
通信突发时控制周期不容易被拖延
日志打开时控制周期更稳定
USB异常时电机控制仍然继续
任务之间的数据所有权清晰
后续增加传感器和通信模块时不会继续堆长主循环
```

## 二十五、实施与验收顺序

按下面的顺序实施，每一步完成后再进入下一步，便于把启动、调度、通信和控制问题分开定位。

1. CubeMX 开启 TIM6 HAL 时基。
2. CubeMX 开启 FreeRTOS CMSIS_V2。
3. CubeMX 开启 TIM7，并确认频率为 1 kHz。
4. 修改 `FreeRTOSConfig.h`，启用静态分配和任务通知。
5. 加入 `LatestValue`，确认容量为 1、存储区按 `portBYTE_ALIGNMENT` 对齐。
6. 加入 `ControlInputHub`。
7. 加入 `TelemetryHub`，并补齐 `<array>`、`<cstddef>`、`<cstdint>` 头文件。
8. 加入 `rtos_entry.h/cpp`，同时包含 `tim.h`、`platform/stm32/timebase.hpp` 和 `stm32h7xx.h`。
9. 修改 `main.c` 的外设启动顺序。
10. 修改 `freertos.c` 的四个静态任务入口。
11. 将 TIM6/TIM7 合并到同一个 `HAL_TIM_PeriodElapsedCallback()`。
12. 为 SPI、I2C、UART、USB 增加任务通知。
13. 把原 `App::process()` 拆成 `controlTick()`、`sensorStep()` 和 `linkStep()`。
14. 将 HostLink 下行改为写入 `ControlInputHub`，并在路由表中只保留地址和 `MotorSlot`。
15. 将 HostLink 上行改为从 `TelemetryHub` 快照读取。
16. 最后把日志和栈统计移到 `DiagnosticsTask`。

启动时必须保持以下顺序：

```c
HAL_Init();
SystemClock_Config();

MX_GPIO_Init();
MX_DMA_Init();
MX_TIM7_Init();
MX_SPI2_Init();
MX_FDCAN1_Init();
MX_FDCAN2_Init();
MX_FDCAN3_Init();
MX_I2C2_Init();
MX_USART10_UART_Init();
MX_USB_DEVICE_Init();

osKernelInitialize();
MX_FREERTOS_Init();
osKernelStart();
```

`AppRtos_Init()` 在创建任务前执行 `App_Init()` 和 `initRtosObjects()`。控制任务入口必须先保存自身句柄，再调用 `HAL_TIM_Base_Start_IT(&htim7)`；否则首个 TIM7 中断可能在句柄尚未登记时到达。

### ISR 最终规则

所有中断都遵循：

```text
HAL 回调
  → 更新自有 RingBuffer 或原子事件
  → 调用 xxxFromISR()
  → 退出中断
```

ISR 中禁止执行 COBS 解码、CRC 计算、Topic 发布、PID 计算、`snprintf`、`CDC_Transmit_HS`、HAL SPI 数据解析和 HAL UART 协议解析。特别是 `HAL_UARTEx_RxEventCallback()` 与 `DMA1_Stream6_IRQHandler()` 应使用相同的抢占优先级（例如 7）。凡是调用 FreeRTOS `FromISR` 接口的中断，优先级数字必须满足：

```text
configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY <= priority <= 15
5、6、7、8……15 允许
0、1、2、3、4 禁止
```

TIM6/TIM7 的 HAL 回调只能保留一份，放在 `stm32h7xx_hal_timebase_tim.c`；`interrupt_bridge.cpp` 不得再定义同名函数。TIM6 分支调用 `HAL_IncTick()`，TIM7 分支调用 `AppRtos_ControlTickFromIsr()`。

### 观测指标与验收目标

重构后持续观察：

- `control_missed_ticks`
- ControlTask、SensorTask、LinkTask 最大执行时间
- CAN 接收队列积压
- UART 丢弃字节数
- `USB tx_dropped`
- SPI/I2C 超时次数
- 各任务栈剩余字数
- BMI088 实际采样间隔
- 电机 CAN 发送间隔

验收目标：

```text
ControlTask 最大执行时间 < 500 us
control_missed_ticks = 0
BMI088 采样间隔约 5 ms
电机发送间隔约 1 ms
USB 压力下控制周期不丢失
USB 堵塞不影响 ControlTask
USB 断开不影响 ControlTask
所有任务栈剩余量超过分配值的 25%
协议测试继续保持 177 项通过
```

验收前还要确认 `SysTick_Handler`、`PendSV_Handler`、`SVC_Handler` 没有重复定义，FreeRTOS 任务、队列、Idle 和 Timer 对象均为静态分配，且 USB 断开、DTR 清零、TX 缓冲满和重新枚举都不会阻塞控制任务。
