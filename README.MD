# STM32H7 Robot Control Framework (`H7RC_Template`)

基于 **STM32H723**、**FreeRTOS (CMSIS-RTOS v2)**、**STM32 HAL**、**C++20** 与 **micro-ROS (ROS 2 Jazzy)** 的分层机器人下位机控制框架，使用 **CMake + Ninja + Arm GNU Toolchain** 交叉编译。

支持 **1000 Hz 电机闭环与状态上报**、**200 Hz BMI088 六轴 IMU**、**多路高频激光测距（MTL1 / STP-23）**、**底盘运动学与机械臂 MIT/力矩控制**，以及基于 USB CDC 的 **micro-ROS 自动重连与轻量调试 CLI 双模切换**。

---

## 一、整体分层架构

工程采用 **四层源码 + 独立 HAL + 第三方库** 的解耦结构，业务与硬件完全隔离：

```text
H7RC_Template/
├── HAL/rccs_slave/              STM32CubeMX CMake 工程、HAL/FreeRTOS/USB 库、链接脚本与 CMakePresets
│   ├── CMakeLists.txt           顶层构建脚本（含 APP_ENABLE_MICROROS 开关与 flash 烧录目标）
│   ├── CMakePresets.json        Debug / Release Ninja 交叉编译预设
│   ├── STM32H723xG_flash.ld     H723 分区链接脚本（DTCMRAM / RAM_D1 / RAM_D2）
│   └── Core/Src/freertos.c      5 个静态 FreeRTOS 任务定义与溢出/分配失败 Hook
│
├── bsp/                         板级支持包（硬件外设与 RTOS 原语封装）
│   ├── can_bus.{hpp,cpp}        FDCAN 封装：SPSC 无锁 RingBuf 接收 + 回调表分发
│   ├── spi_bus.{hpp,cpp}        SPI DMA 封装：静态互斥锁 + 二值信号量同步
│   ├── i2c_bus.{hpp,cpp}        I2C DMA 封装：静态互斥锁 + 二值信号量同步
│   ├── uart_port.{hpp,cpp}      UART Circular RX DMA（含 IDLE 过滤）+ 剩余超时循环阻塞/非阻塞读写
│   ├── usb_cdc.{hpp,cpp}        USB CDC 字节流封装：剩余超时阻塞读写 + 64B ZLP 补包 + DTR 在线检测
│   ├── dma_buffer.{hpp,cpp}     RAM_D2 (.dma_buffer) 段宏与 DMA 地址范围校验
│   ├── latest_value.hpp         跨任务最新值邮箱（短临界区拷贝）与抗抢占时差回绕 sampleFresh()
│   ├── log.{hpp,cpp}            互斥锁保护的 SEGGER RTT 格式化日志（不占用 USB 串口）
│   └── timebase.hpp             毫秒时基封装
│
├── components/                  纯算法与通用容器层（0 HAL、0 FreeRTOS、0 业务依赖）
│   ├── containers/ringbuf.{h,c} C11/C++20 双模兼容 SPSC 无锁镜像下标环形缓冲区
│   └── control/
│       ├── pid.hpp              通用 PID 控制器
│       └── fuzzy_pid.hpp        模糊自适应 PID 控制器
│
├── devices/                     0 耦合独立设备驱动库（仅依赖 C++20 标准库，可直接复用至任意工程）
│   ├── imu/bmi088.{hpp,cpp}     BMI088 六轴 IMU（通过 IoOps 回调兼容裸机阻塞与 RTOS SPI DMA）
│   ├── laser/
│   │   ├── mtl1.hpp             MTL1 激光测距字节流解析器（含故障帧统计）
│   │   └── stp23.hpp            STP-23 激光测距字节流解析器
│   └── motors/
│       ├── dji_motor.hpp        DJI GM6020 / M3508 / M2006 协议编解码与同帧组包
│       ├── dm_motor.hpp         达妙 DM4310 / DM4340 MIT / 位置速度 / 速度协议编解码
│       ├── rs_motor.hpp         RobStride RS01 / RS05 扩展帧协议编解码
│       └── vesc_motor.hpp       VESC 电调扩展帧协议编解码
│
├── app/                         整机业务、数据总线与任务调度层
│   ├── robot_config.hpp         整机参数中心（CAN ID、片选引脚、底盘几何、PID、超时阈值）
│   ├── board.{hpp,cpp}          外设实例、RAM_D2 DMA 缓冲区与全部 HAL/USB 中断桥接
│   ├── data_hub.hpp             跨任务线程安全数据中心（控制输入快照 + 电机/IMU/多路激光遥测快照）
│   ├── rtos_entry.{h,cpp}       5 个 FreeRTOS 任务入口、RAM_D1 堆放置、TIM7 1 kHz 节拍与 DWT CPU 统计
│   ├── motor_adapter.hpp        电机工程适配、100 ms 超时/故障回零门控、DJI 组包与 MIT 使能状态机
│   ├── laser_channel.hpp        泛型多路激光通道模板（统一封装 MTL1 / STP-23 与故障帧序号递增）
│   ├── chassis.{hpp,cpp}        麦克纳姆轮 / 全向轮逆运动学与四轮速度闭环 PID
│   ├── microros_port.{hpp,cpp}  micro-ROS 底层移植层（8B 头部 FreeRTOS 分配器 + 内存统计 + USB Transport + 时钟）
│   ├── microros_node.{hpp,cpp}  micro-ROS 节点：4 状态自动重连、1000 Hz 遥测发布、控制订阅与使能服务
│   ├── usb_cli.{hpp,cpp}        轻量 USB 串口文本调车终端（关闭 micro-ROS 时启用）
│   └── app.{hpp,cpp}            整机装配、CAN 订阅路由与 5 个任务主步进逻辑
│
└── third_party/
    ├── segger_rtt/              SEGGER RTT 实时日志源码
    └── micro_ros/               交叉编译好的 libmicroros.a 与头文件（含自定义 h7_interfaces）
```

### 数据流向概览

```text
  [上位机 ROS 2 Jazzy] ◀══ USB CDC (micro_ros_agent) ══▶ [linkTask: MicroRosNode]
                                                               │          ▲
                                      下行指令(/cmd_vel,/arm_cmd)          │ 上行遥测(/motor_state,/imu,/laser)
                                                               ▼          │
                                                        [app::DataHub 线程安全快照]
                                                        ▲          ▲            │
                         1000 Hz 电机反馈 ───────────────┘          │            ▼ 1000 Hz 读取指令
                 [controlTask (TIM7 1kHz)]                         │     [controlTask] ──▶ FDCAN1/2 控制帧
                 [sensorTask  (200 Hz)]   ──▶ SPI2 DMA (BMI088) ───┤
                 [laserTask   (1000 Hz)]  ──▶ UART10/7 (多路激光) ──┘
```

---

## 二、FreeRTOS 任务分工与内存规划

### 1. 五任务分工

| 任务 | 优先级 | 静态栈大小 | 调度机制 | 核心职责 |
| --- | --- | --- | --- | --- |
| `controlTask` | `osPriorityRealtime` | 8 KB (`2048×4`) | `TIM7` 1 kHz 硬件中断 + `ulTaskNotifyTake` | 处理机械臂使能/失能、分发 CAN 反馈、执行底盘运动学与 PID、100 ms 超时安全门控、发送 CAN 控制帧并发布电机快照 |
| `sensorTask` | `osPriorityHigh` | 6 KB (`1536×4`) | `vTaskDelayUntil` (5 ms / 200 Hz) | 上电初始化 `BMI088`（失联自动重连自愈），严格 200 Hz 采集六轴加速度与角速度写入 `DataHub` |
| `laserTask` | `osPriorityHigh` | 2 KB (`512×4`) | `vTaskDelayUntil` (1 ms / 1 kHz) | 非阻塞排空多路激光串口 DMA（`UART10` `MTL1` + `UART7` `STP-23`），整包发布多路激光快照 |
| `linkTask` | `osPriorityAboveNormal` | 12 KB (`3072×4`) | `vTaskDelayUntil` (1 ms) / USB 信号量 | 默认运行 **micro-ROS**（断线重连状态机、非阻塞接收指令、高频遥测上报）；关闭宏时切为 `UsbCli` 文本调车终端 |
| `diagnosticTask` | `osPriorityLow` | 4 KB (`1024×4`) | `vTaskDelayUntil` (1000 ms / 1 Hz) | 通过 SEGGER RTT 输出 CPU 占用率、控制丢拍、各任务栈水位、设备在线掩码、CAN 统计及 micro-ROS 堆占用 |

### 2. STM32H723 内存分区

| RAM 区域 | 容量 | 用途 |
| --- | --- | --- |
| `DTCMRAM` (`0x20000000`) | 128 KB | `.data`、`.bss`、各 FreeRTOS 静态任务栈与 micro-ROS 静态实体池 |
| `RAM_D1` (`0x24000000`) | 320 KB | `.rtt`（SEGGER RTT 缓冲）与 `.freertos_heap`（48 KB `ucHeap`，`heap_4.c` 供 micro-ROS 使用） |
| `RAM_D2` (`0x30000000`) | 32 KB | `.dma_buffer`（SPI2 / UART7 / UART10 DMA 收发缓冲，避开不可 DMA 的 DTCM） |
| `FLASH` (`0x08000000`) | 1 MB | 固件代码与只读数据 |

### 3. 默认外设与电机映射（集中配置于 `app/robot_config.hpp`）

| 总线 / 接口 | 外设 / 设备 | 地址 / 引脚说明 |
| --- | --- | --- |
| `FDCAN1` | 底盘 4 × M3508 (`left_front`, `right_front`, `right_back`, `left_back`) | 反馈 ID `0x201 ~ 0x204`，控制帧组 `0x200` |
| `FDCAN2` | 关节 1: DJI GM6020 (`joint1`) | `ID = 5`，反馈 `0x209`，电压控制帧 `0x2FF[0]` |
| `FDCAN2` | 关节 2: RobStride RS01 (`joint2`) | `ID = 0x03`（MIT 模式） |
| `FDCAN2` | 关节 3: 达妙 DM4310 (`joint3`) | `CAN_ID = 0x03`，`MasterID = 0x23`（MIT 模式） |
| `SPI2` (DMA) | BMI088 六轴 IMU | 加速度计片选 `PC0`，陀螺仪片选 `PC3` |
| `UART10` (DMA) | 前向激光 `laser_front_` (`MTL1`) | 对应 `LaserIndex::front` (`bit0`) |
| `UART7` (DMA) | 后向激光 `laser_back_` (`STP-23`) | 对应 `LaserIndex::back` (`bit1`) |
| `USB_OTG_HS` (FS PHY) | 虚拟串口 CDC | 专用于 micro-ROS Custom Transport 或 `UsbCli` |

---

## 三、micro-ROS 通信接口表

节点名：`/h7_robot`

| 方向 | 名称 | 消息 / 服务类型 | QoS | 频率与说明 |
| --- | --- | --- | --- | --- |
| 上行发布 | `/motor_state` | `h7_interfaces/msg/MotorState` (92 B) | `BEST_EFFORT` | **1000 Hz**；含 `online_mask`、`fault_mask` 与 7 颗电机 `pos/vel/torque` |
| 上行发布 | `/imu/data_raw` | `sensor_msgs/msg/Imu` | `BEST_EFFORT` | **200 Hz**（按 `sequence` 事件驱动，已对时填 ROS 纪元时间，`orientation_covariance[0] = -1`） |
| 上行发布 | `/laser_range` | `h7_interfaces/msg/LaserRange` (24 B) | `BEST_EFFORT` | **事件驱动（~385 Hz）**；最多支持 4 路，含 `online_mask` / `updated_mask` / `fault_mask` / `distance_mm[4]` |
| 下行订阅 | `/cmd_vel` | `geometry_msgs/msg/Twist` | `RELIABLE` | 底盘速度指令 (`vx`, `vy`, `omega`)，**100 ms 超时自动归零** |
| 下行订阅 | `/arm_cmd` | `h7_interfaces/msg/ArmCommand` (48 B) | `RELIABLE` | 机械臂指令，`joint_mask` 按位选择更新 `j1`(bit0) / `j2`(bit1) / `j3`(bit2)，**100 ms 超时自动归零** |
| 服务 | `/arm_enable` | `std_srvs/srv/SetBool` | `RELIABLE` | `data: true` 请求使能 RS01 & DM4310；`data: false` 清零机械臂指令并请求失能 |

---

## 四、使用方法

### 1. 环境依赖
- **交叉编译工具链**：`arm-none-eabi-gcc` / `arm-none-eabi-g++`（加入 `PATH`）
- **构建工具**：`cmake >= 3.22`、`ninja`、`openocd`（DAPLink 烧录）
- **上位机 ROS 2**：Ubuntu 24.04 + **ROS 2 Jazzy** + `micro_ros_agent` + `h7_interfaces`

### 2. 编译与烧录固件

```bash
cd HAL/rccs_slave

# 首次配置（Debug 或 Release）
cmake --preset Debug

# 编译生成 HAL/rccs_slave/build/Debug/rccs_slave.elf
cmake --build --preset Debug

# 编译并通过 DAPLink (OpenOCD) 一键烧录验证复位
cmake --build --preset Debug --target flash
```

#### 切换为串口文本调试终端（`UsbCli`）
如需临时关闭 micro-ROS、通过串口助手直接敲命令调车（`help` / `stat` / `arm` / `j1..j3` / `chassis`），关闭 `APP_ENABLE_MICROROS` 重新编译即可：

```bash
cd HAL/rccs_slave
cmake --preset Debug -DAPP_ENABLE_MICROROS=OFF
cmake --build --preset Debug --target flash
```

### 3. 上位机联调（ROS 2 Jazzy）

> 每次新开终端需先加载 ROS 2 与自定义消息工作空间环境（建议写入 `~/.bashrc`）。

```bash
source /opt/ros/jazzy/setup.bash
source ~/microros_ws/install/local_setup.bash
```

#### 步骤 1：启动 `micro_ros_agent`
推荐先查 `by-id` 稳定路径，避免与 DAPLink 虚拟串口互换 `ttyACM0`/`ttyACM1`：

```bash
ls -l /dev/serial/by-id/
ros2 run micro_ros_agent micro_ros_agent serial \
    --dev /dev/serial/by-id/usb-DLPU_JD_RCCS_Slave_CDC_*-if00
```
*(若提示权限不足，执行 `sudo usermod -aG dialout $USER` 后重新登录，或临时 `sudo chmod 666 /dev/ttyACM*`。)*

#### 步骤 2：订阅高频遥测与测频
> `ros2 topic echo` 订阅 `BEST_EFFORT` 话题时**必须**加 `--qos-reliability best_effort`；代码中 Python 使用 `qos_profile_sensor_data`，C++ 使用 `rclcpp::SensorDataQoS()`。

```bash
ros2 node list
ros2 topic list
ros2 service list

# 测真实频率
ros2 topic hz /motor_state
ros2 topic hz /imu/data_raw
ros2 topic hz /laser_range

# 查看实时数据
ros2 topic echo --qos-reliability best_effort /motor_state
ros2 topic echo --qos-reliability best_effort /imu/data_raw
ros2 topic echo --qos-reliability best_effort /laser_range
```

#### 步骤 3：下发控制指令与调用服务
> **安全提示**：控制指令有 **100 ms 超时回零保护**，测试时需以 `>10 Hz` 持续发布；实测前务必架空车轮并确认机械臂活动空间安全。

```bash
# 使能 / 失能机械臂
ros2 service call /arm_enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /arm_enable std_srvs/srv/SetBool "{data: false}"

# 20 Hz 下发底盘速度
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {z: 0.0}}"

# 50 Hz 下发机械臂单关节测试指令（例：joint_mask=2 仅控 j2）
ros2 topic pub -r 50 /arm_cmd h7_interfaces/msg/ArmCommand \
    "{joint_mask: 2, j2_pos: 0.0, j2_vel: 0.0, j2_kp: 2.0, j2_kd: 0.2, j2_torque: 0.0}"
```

### 4. 修改自定义消息或 `colcon.meta` 后更新静态库

如需新增 `.msg` / `.srv` 或调整实体上限（`RMW_UXRCE_MAX_*` / `MTU`）：
1. 修改 `~/microros_ws` 中的 `h7_interfaces` 或 `h723_colcon.meta`；
2. 电脑端重新编译接口包：`cd ~/microros_ws && colcon build --packages-select h7_interfaces`；
3. 单片机端重新生成静态库（编译参数须与 `HAL/rccs_slave/cmake/gcc-arm-none-eabi.cmake` 一致：`-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard`，并在 `stream_framing_protocol.h` 保持 `uint8_t wb[192]` 以支持 1000 Hz 单包直发）：
   ```bash
   cd ~/microros_ws
   source /opt/ros/jazzy/setup.bash
   source install/local_setup.bash
   ros2 run micro_ros_setup build_firmware.sh \
       ~/microros_ws/stm32h723_toolchain.cmake \
       ~/microros_ws/h723_colcon.meta
   ```
4. 将新生成的 `libmicroros.a` 与 `include/` **一并同步覆盖**至 `third_party/micro_ros/` 后重新编译固件。

---

## License

GPL-3.0 License
