# STM32H7 Robot Control Framework

基于 **STM32H723**、**FreeRTOS (CMSIS-RTOS v2)**、**STM32 HAL** 和 **C++20** 的精简四层机器人控制模板，使用 `xmake` 与 `Arm GNU Toolchain` 交叉编译。

## 四层目录架构

```text
bsp/                         板级支持包（硬件与 RTOS 原语封装）
├── HAL/rccs_slave/          CubeMX 生成代码、FreeRTOS、USB Device 与链接脚本
├── can_bus.{hpp,cpp}        FDCAN 封装：无锁 RingBuf 接收 + 内置函数指针/成员回调表分发
├── spi_bus.{hpp,cpp}        SPI DMA 封装：FreeRTOS 静态互斥锁 + 二值信号量同步等待
├── i2c_bus.{hpp,cpp}        I2C DMA 封装：FreeRTOS 静态互斥锁 + 二值信号量同步等待
├── uart_port.{hpp,cpp}      UART Circular RX DMA (含空 IDLE 过滤) + 信号量阻塞/非阻塞读写
├── usb_cdc.{hpp,cpp}        USB CDC 字节流封装：信号量阻塞超时 read/write + 64B ZLP 补包（可直接对接 micro-ROS transport）
├── dma_buffer.{hpp,cpp}     RAM_D2 (.dma_buffer) 段宏与 DMA 地址范围校验
├── latest_value.hpp         跨任务最新值容器（轻量临界区拷贝）与带时间戳 Sample<T>
├── log.{hpp,cpp}            多任务互斥锁保护的 SEGGER RTT 格式化日志
└── timebase.hpp             毫秒时基封装

components/                  纯算法与通用容器层（0 HAL、0 FreeRTOS、0 业务依赖）
├── containers/
│   └── ringbuf.{h,c}        C11/C++20 双模兼容 SPSC 无锁镜像下标环形缓冲区
└── control/
    ├── pid.hpp              通用 PID 控制器
    └── fuzzy_pid.hpp        模糊自适应 PID 控制器

devices/                     0 耦合独立设备驱动库（仅依赖 C++20 标准库，单文件/双文件可直接拷入任意工程）
├── imu/
│   └── bmi088.{hpp,cpp}     BMI088 六轴 IMU（通过 IoOps 回调兼容裸机阻塞 SPI 与 RTOS DMA）
├── laser/
│   ├── mtl1.hpp             MTL1 激光测距字节流解析器
│   └── stp23.hpp            STP-23 激光测距字节流解析器
└── motors/
    ├── dji_motor.hpp        DJI GM6020 / M3508 / M2006 协议编解码与同帧组包
    ├── dm_motor.hpp         达妙 DM4310 / DM4340 MIT/位置速度/速度协议编解码
    ├── rs_motor.hpp         RobStride RS01 / RS05 扩展帧协议编解码
    └── vesc_motor.hpp       VESC 电调扩展帧协议编解码

app/                         整机业务与任务调度层
├── board.{hpp,cpp}          硬件外设实例、RAM_D2 DMA 缓冲区与全部 HAL/USB 中断回调桥接
├── rtos_entry.{h,cpp}       FreeRTOS 四任务入口、TIM7 1 kHz 控制节拍与 DWT CPU 占用率统计
├── data_hub.hpp             跨任务控制指令快照与传感器/电机遥测交换中心
├── motor_adapter.hpp        裸电机驱动工程适配、超时/故障回零保护、DJI 组包与 MIT 使能状态机
├── chassis.{hpp,cpp}        麦克纳姆轮逆运动学与四轮速度闭环 PID
└── app.{hpp,cpp}            整机设备装配、CAN 回调订阅及四个 RTOS 任务主逻辑
```

## FreeRTOS 任务划分

| 任务 | 优先级 | 调度机制 | 核心职责 |
| --- | --- | --- | --- |
| `controlTask` | `osPriorityRealtime` | `TIM7` 1 kHz 硬件中断 + `ulTaskNotifyTake` | 批量分发 CAN 反馈、读取控制快照、底盘运动学与 PID、电机安全门控与 CAN 控制帧发送 |
| `sensorTask` | `osPriorityHigh` | `vTaskDelayUntil` (5 ms / 200 Hz) + SPI DMA 信号量 | 上电顺序初始化 `BMI088`，200 Hz 六轴采样，读取 `UART10` DMA 字节流喂入 `MTL1` 并发布遥测 |
| `linkTask` | `osPriorityAboveNormal` | `UsbCdc::read` 信号量阻塞等待 | 预留给后续 **micro-ROS** Custom Transport 与 Node/Executor 接入（平时阻塞休眠 0% CPU） |
| `diagnosticTask` | `osPriorityLow` | `vTaskDelayUntil` (1000 ms) | 输出 DWT 实时 CPU 占用率、控制丢拍计数、各任务剩余栈水位及 FDCAN 收发统计 |

## 构建方式

配置交叉编译工具链路径（指向工具链根目录，不含 `bin`）：

```bash
xmake f --sdk="<arm-gnu-toolchain-path>" -m debug
xmake -r
```

Release 构建：

```bash
xmake f -m release
xmake
```

输出固件位于 `build/cross/arm/<mode>/application.elf`。

## 后续接入 micro-ROS 指引

1. 使用与 `xmake.lua` 一致的编译参数（`-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard`）生成 `libmicroros.a` 与 `include/`，放入 `third_party/micro_ros/`。
2. 在 `FreeRTOSConfig.h` 启用 `configSUPPORT_DYNAMIC_ALLOCATION 1` 与 `heap_4.c`（并在 `script/read_hal_makefile.lua` 放开 `heap_4.c`）供 micro-ROS `rcutils_allocator_t` 使用。
3. 将 `rmw_uros_set_custom_transport` 的 `open/close/write/read` 直接对接至 `app::board().usb_cdc` 的 `hostReady()`、`write(..., timeout_ms)`、`read(..., timeout_ms)`。
4. 在 `App::linkStep()` 中运行 Agent 断线重连状态机与 `rclc_executor_spin_some`，通过 `app::DataHub` 读写控制指令与传感器遥测。

## License

GPL-3.0 License
