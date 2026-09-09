# 上下位机 USB 消息协议

下位机（STM32H723）与上位机（Linux / ROS2）通过 USB CDC 交换 COBS 帧。

**两端共用同一份源码**，不要各自手抄定义：

| 文件 | 内容 |
|---|---|
| `components/protocol/message_ids.hpp` | 消息 ID、方向、payload 尺寸 |
| `components/protocol/wire_messages.hpp` | payload 线上结构体 + `encode`/`parse` |

这两个文件零 HAL 依赖，只用标准头，可直接编译进 Linux 程序。

## 帧格式

```
raw  = message_id(1) + payload + crc16_ccitt_false(2, 小端)
wire = COBS(raw) + 0x00
```

- CRC 覆盖 `message_id + payload`，初值 `0xFFFF`，多项式 `0x1021`（CRC-16/CCITT-FALSE）
- `0x00` 只作帧分隔符出现，COBS 保证载荷内无零字节
- 所有多字节字段小端；`float` 为 4 字节 IEEE754 按位传输
- payload 上限 `max_payload_size` = 253 字节（`max_raw_frame_size` 256 减去 ID 和 CRC）。
  超了 `StreamEncoder::encodeFrame()` 会在运行时返回 `invalid_argument`，计入 `tx_dropped`

> **注意 USB 速率**：本工程用的是 `USB_OTG_HS` 外设，但配置为
> `PCD_SPEED_FULL` + `USB_OTG_EMBEDDED_PHY`（见 `usbd_conf.c`），实际是
> **Full Speed**，bulk 端点最大包长 **64 字节**。
> `CDC_Transmit_HS` / `CDC_Receive_HS` 里的 `_HS` 是外设实例名，**不是**
> 信号速率——别据此以为是 High Speed 而按 512 字节包长去设计缓冲。

USB CDC 是字节流，解析不得把 USB 包边界当作消息边界。以下情况都必须正确处理：
一个 USB 包含多帧、一帧被拆到多个包、一次回调只收到半帧、分隔符正好在包边界。
`StreamDecoder` 是逐字节状态机，天然满足这些要求。

实现：`stream_encoder.hpp`（组帧）、`stream_decoder.hpp`（字节流解帧，带丢帧重同步）。

## 消息表

| ID | 名称 | 方向 | Payload | 字节 | 周期 |
|---|---|---|---|---|---|
| `0x01` | `laser_distance` | dev→host | `u32 distance_mm` | 4 | 20 ms |
| `0x02` | `chassis_vel_cmd` | host→dev | `f32 vx, vy, omega` | 12 | 上位机决定 |
| `0x03` | `dji_motor_cmd` | host→dev | `MotorCmdWire` | 25 | 上位机决定 |
| `0x04` | `dm_motor_cmd` | host→dev | `MotorCmdWire` | 25 | 上位机决定 |
| `0x05` | `rs_motor_cmd` | host→dev | `MotorCmdWire` | 25 | 上位机决定 |
| `0x40` | `motor_state` | dev→host | `MotorStateWire` ×6 电机 | 23 | 10 ms |
| `0x41` | `imu_state` | dev→host | `6×f32 + u32` | 28 | 5 ms |
| `0x42` | `link_stats` | dev→host | `8×u16` | 16 | 500 ms |

方向由 `protocol::direction()` 固定。收到方向不符的帧一律丢弃。

**ID 区段划分**（扩展时按区段取号）：

```
0x01         历史遗留遥测（保留兼容）
0x02 - 0x05  已用：底盘 / 各族电机命令
0x06 - 0x1F  预留：执行器命令   (host -> dev)
0x20 - 0x3F  预留：配置 / 握手  (双向)
0x40 - 0x5F  遥测              (dev -> host)，新增遥测一律进这里
0x60 - 0xFF  预留
```

## 电机寻址

`MotorCmdWire` 用 **真实总线 ID + 所在 CAN 总线号** 寻址：

```cpp
struct [[gnu::packed]] MotorCmdWire {
    uint8_t  can_bus;     // 1 / 2 / 3
    uint16_t bus_id;      // 真实总线 ID，2 字节（DJI 的 0x201 已超 255）
    uint8_t  motor_type;  // 类型断言，0xFF = 不校验
    uint8_t  mode;        // WireMotorMode
    float pos_rad, vel_rad_s, torque_nm, kp, kd;
};
```

当前路由表（`robot/link/motor_route.hpp`，全部在 CAN2）：

| 消息 | can_bus | bus_id | 电机 | 类型 |
|---|---|---|---|---|
| `0x03` | 2 | `0x201` | 底盘左前 | M3508 |
| `0x03` | 2 | `0x202` | 底盘右前 | M3508 |
| `0x03` | 2 | `0x203` | 底盘右后 | M3508 |
| `0x03` | 2 | `0x204` | 底盘左后 | M3508 |
| `0x04` | 2 | `0x001` | DM4310（反馈 `0x11`） | DM_J4310_2EC |
| `0x05` | 2 | `0x003` | RS01（host_id `0xFD`） | RS01 |

`mode` 取值（`WireMotorMode`）：`0` 力矩 / `1` 速度 / `2` 位置 / `3` 位置速度 / `4` MIT。
超出范围的帧被拒收并计入 `bad_field`。

`motor_type` 是**断言**而非配置：类型在固件里是构造期决定的，上位机填了具体
类型就必须和实配一致，否则拒收 —— 上位机配置写错时会立刻暴露，而不是悄悄
控错电机。填 `0xFF` 跳过校验（手工调试用）。各族取值见 `message_ids.hpp` 的
`WireDjiMotorType` / `WireDmMotorType` / `WireRsMotorType`。

## 命令超时是安全机制

USB 命令 publish 进固件现有的 `CommandTopic`，因此自动继承其超时语义
（`motor_command_guard.hpp`）：**超过 100 ms 没有新命令，电机命令过期变成零命令。**

所以上位机**必须周期性重发命令**（建议 ≥ 50 Hz），不能只发一次。
好处是 USB 断开 / 上位机崩溃时电机自动归零，不需要额外的心跳消息。

## 底盘的两条控制入口

底盘 4 个轮子的 `command` 话题平时由 `WheelVelController`（速度环）每拍写入。

- **`0x02` 底盘速度**：走速度环，正常用法。
- **`0x03` 直控轮子力矩**：调试 / 自定义控制器用法。收到后该轮进入 100 ms
  的"直控窗口"，速度环跳过它、不覆盖 USB 给的力矩；上位机停发后窗口过期，
  速度环无缝接回。

没有这个仲裁的话，`0x03` 发给底盘轮的命令会被速度环每拍无条件覆盖，表现为
"命令发下去了但完全没作用"。仲裁由 `HostLink::wheelDirectMask()` 生成，
传给 `Robot::processControllers()`。

## 链路诊断（0x42）

八个计数器：`crc_error / cobs_error / frame_too_long / unknown_id /
bad_length / bad_field / route_miss / tx_dropped`。饱和在 `0xFFFF` 不回卷。

**正常运行时应长期全 0。** 非 0 的含义：

| 计数器 | 说明 |
|---|---|
| `crc_error` | 线路误码，或两端 CRC 实现不一致 |
| `cobs_error` | 串口没设 raw 模式（`0x00` 被内核改动），或帧被截断 |
| `unknown_id` | 上位机发了下位机不认识的 ID（版本不同步） |
| `bad_length` | payload 长度与期望不符（**改了协议但只更新了一端**） |
| `bad_field` | `mode` 越界、`motor_type` 与实配不符，或有 NaN/Inf 参数 |
| `route_miss` | `(can_bus, bus_id)` 在路由表里查不到 |
| `tx_dropped` | 发送缓冲满 —— 上位机没在读，或遥测周期配得太快 |

## 数据流

```
上位机 -> 下位机:
  USB ISR -> CDC_Receive_HS -> AppUsb_OnReceiveFromIsr
    -> UsbCdc::onReceiveFromIsr -> SPSC 环 (1024 B)
  主循环: HostLink::processRx -> popRxByte (限额 256 B/轮)
    -> StreamDecoder::pushByte -> FrameView -> RX 表校验分发
      |- 0x02 -> chassis.vel_cmd -> ChassisController -> 速度环 -> 轮命令
      |- 0x03/04/05 -> 路由表 -> CommandTopic<MotorCommand>
                              -> readMotorCmd 守卫 -> *Tx -> CAN

下位机 -> 上位机:
  设备驱动 -> StateTopic::publish()
  主循环: HostLink::processTx -> 到周期 -> encode
    -> StreamEncoder::encodeFrame -> UsbCdc::appendTx (512x2 双缓冲)
    -> UsbCdc::processTx -> CDC_Transmit_HS
```

RX 校验顺序（任一不通过即丢帧并计数）：ID 在表里 → 方向是 host→dev →
payload 长度**完全相等** → 数值合理性（`isSane`：mode 范围 + 所有 float
必须有限）→ 路由命中 → 类型断言。

## NaN / Inf 必须挡在控制链之外

CRC 和 COBS 挡不住 NaN/Inf —— 它们的位模式是完全合法的字节，能原样穿过
校验。但 NaN 参与任何比较都返回假，会**绕过限幅逻辑**，一旦进入 PID 或
电机命令就会污染整条控制链。

所以命令类消息在下发前必须过 `protocol::isSane()`（`wire_messages.hpp`）：
检查 `mode` 在枚举范围内，且全部 float 参数为有限值。不通过的帧丢弃并计入
`bad_field`。

这个函数两端都能用：上位机在发送前自检更好 —— 与其让下位机静默丢弃，不如
在源头就发现自己算出了 NaN。

## 上位机（Linux / ROS2）怎么接

需要的全部协议代码：

```
components/protocol/{message_ids,wire_messages,protocol_limits,crc16,
                     cobs_codec,frame_codec,stream_decoder,stream_encoder}.hpp
third_party/nanocobs/{cobs.h,cobs.c}
```

推荐把本仓库作为 **git submodule** 挂进 ROS2 workspace，这样固件改了协议，
上位机 `git submodule update` 就同步，不存在两份手抄的定义。

CMakeLists 要点：

```cmake
target_include_directories(your_node PRIVATE
    ${REPO_ROOT} ${REPO_ROOT}/third_party/nanocobs)
target_sources(your_node PRIVATE ${REPO_ROOT}/third_party/nanocobs/cobs.c)
```

**`cobs.c` 必须按 C 编译**，它用了 C99 复合字面量（`&(type){...}`），
那是合法 C 但不是合法 C++。CMake 按扩展名选编译器，默认就是对的 ——
只要别给它加 `LANGUAGE CXX` 属性。

节点结构：

- 串口读线程 → `StreamDecoder::pushByte` → `frame_ready` → 按
  `frame.message_id` 分派 → `parse()` → 填 ROS2 消息 → publish
- ROS2 subscription 回调 → `encode()` → `StreamEncoder::encodeFrame`
  → `write()` 到串口（记得按 ≥50 Hz 周期重发，见"命令超时"一节）

建议映射：

| 消息 | ROS2 话题 / 类型 |
|---|---|
| `0x01` | `sensor_msgs/Range` |
| `0x40` | 自定义 `MotorState[]`，按 `(can_bus, bus_id)` 分键 |
| `0x41` | `sensor_msgs/Imu` |
| `0x02` ← | 订阅 `geometry_msgs/Twist`（`cmd_vel`） |
| `0x03/04/05` ← | 订阅自定义 `MotorCommand` |

两个容易踩的坑：

1. **串口必须设 raw 模式**（`cfmakeraw`）。否则内核行规程会翻译 `0x00`、
   `0x0D`、`0x0A`，COBS 帧直接废掉，表现为 `cobs_error` 暴涨。
2. **用 `/dev/serial/by-id/...` 或 udev 规则**，不要用 `/dev/ttyACM0` ——
   后者会随插拔顺序漂移。

可运行的参考实现见 `tools/host_link_demo/`（单文件 C++，不依赖 ROS2）：

```bash
cd tools/host_link_demo && make
./host_link_demo /dev/serial/by-id/usb-...                    # 只看遥测
./host_link_demo /dev/serial/by-id/usb-... --chassis 0.2 0 0  # 发底盘速度
./host_link_demo /dev/serial/by-id/usb-... --dji-torque 2 0x201 0.5
```

## 怎么加新消息

1. `message_ids.hpp`：按方向区段加枚举值，更新 `direction()`
2. `wire_messages.hpp`：加 `[[gnu::packed]]` 结构体、`static_assert(sizeof(...))`
   写死线上尺寸、白名单加一行 `is_wire_message`，更新 `expectedPayloadSize()`
3. `host_link.hpp`：`rx_entry_count` 或 `tx_entry_count` 加 1
4. `host_link.cpp`：往 `rx_table` / `tx_table` 加一行 + 写对应静态函数
5. 上位机 `git submodule update` —— 契约自动同步

传输层、构建脚本、其它消息都不用碰。

### packed 结构体的访问规则（必须遵守）

| 风险 | 后果 |
|---|---|
| 取 packed 成员的地址 / 绑引用 | `-Waddress-of-packed-member` + `-Werror` → 编译失败 |
| `reinterpret_cast` payload 指针成结构体指针 | 严格别名 UB，release 是 `-O3`，会被优化出错 |

规则：**只用 `std::memcpy` 整体搬运**。`wire_messages.hpp` 提供的
`encode()`/`parse()` 已经把这条封死了 —— 一律走它们，不要自己拼 memcpy。

（packed 在这里同时也是对 Cortex-M7 的保护：`VLDR` 要求 4 字节对齐，加了
packed 后 GCC 按字节访问；反倒是**不加** packed 去 cast 未对齐缓冲区才会
HardFault。）

## 测试

```bash
cd tests && xmake -P . && xmake run -P . protocol_tests
```

协议层零 HAL 依赖，所以这些测试在开发机上直接跑，不用烧板子。覆盖：
消息往返、布局尺寸断言、长度/模式/类型校验、CRC 篡改检测、垃圾字节后重同步、
超长帧恢复、payload 上限、路由表查找。
