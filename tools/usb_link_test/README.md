# STM32 USB 电机控制台（macOS / Linux）

这个程序通过 STM32H7 的 USB CDC 端口发送仓库中同一份 COBS + CRC 协议。它会以
约 1000 Hz 持续刷新当前目标，因此下位机 100 ms 命令超时可以作为 USB 断开时的最后
安全保护。程序退出、Ctrl+C 或 Ctrl+D 时会发送 3 次全部零命令。

当前槽位和固件配置如下：

| 名称 | 槽位 | 消息 | 类型 |
| --- | ---: | --- | --- |
| `lf` / `left_front` | 0 | DJI `0x02` | M3508 |
| `rf` / `right_front` | 1 | DJI `0x02` | M3508 |
| `rb` / `right_back` | 2 | DJI `0x02` | M3508 |
| `lb` / `left_back` | 3 | DJI `0x02` | M3508 |
| `dm4310` / `joint1` | 4 | DM `0x03` | DM-J4310-2EC |
| `rs01` / `joint2` | 5 | RS `0x04` | RS01 |
| `rs05` / `joint3` | 6 | RS `0x04` | RS05 |

USB 消息使用逻辑槽位。CAN 总线和 CAN 电机 ID 已经由 STM32 固件路由，上位机不
需要手工拼 CAN 帧。当前固件代码配置为底盘 CAN1，机械臂 CAN2；DM4310 的命令
ID 是 `0x01`，RS01 是 `0x03`，RS05 是 `0x01`。若硬件 ID 改动，应先修改固件
配置，再保持协议槽位不变。

## 编译

```sh
cd tools/usb_link_test
make
./usb_link_test --list
```

`--list` 会列出 macOS 的 `/dev/cu.usbmodem*`。选择标识为 `RCCS_Slave CDC`
的端口；CMSIS-DAP / ST-Link 调试器端口不是这个协议端口。

```sh
./usb_link_test /dev/cu.usbmodemXXXX
```

USB CDC 不使用真实波特率，程序仍设置 `115200` 作为 macOS 串口兼容配置。串口
会使用 raw 模式，并打开 DTR，让固件开始发送遥测。

## 终端命令

目标命令会自动以约 1000 Hz 重复发送，不要在电机运行时只发一次：

```text
chassis 0.30 0 0              # 底盘前进 0.30 m/s
chassis 0 0.20 0              # 底盘左移 0.20 m/s
chassis 0 0 0.50              # 原地逆时针旋转
wheel lf 0.3                  # 左前轮直接力矩控制，Nm
joint1 0.5 0 20 1 0           # DM4310：pos/vel/kp/kd/tor
joint2 0.3 0 20 1 0           # RS01：pos/vel/kp/kd/tor
joint3 -0.2 0 20 1 0          # RS05：pos/vel/kp/kd/tor
arm 0.0 0.3 -0.2 20 1          # 三关节位置：DM4310、RS01、RS05
stop chassis                   # 底盘零速度和零力矩
stop arm                       # 三个机械臂电机零 MIT 命令
stop all                       # 全部零命令
status                         # 目标、反馈和链路统计
watch motors                   # 每约 250 ms 打印电机反馈
watch all                      # 额外打印 IMU/激光/链路遥测
watch off                      # 关闭周期遥测打印
q                              # 安全退出
```

底盘速度的坐标约定是 `+vx` 向前、`+vy` 向左、`+omega` 逆时针。`wheel` 会让
对应底盘轮进入固件的 100 ms 直控窗口；重新输入 `chassis`（或兼容别名 `v`）后，上位机发送一轮零轮矩，
窗口过期后由下位机速度环接管。`stop` 是零目标，不是失能或机械抱闸；有重力
负载时必须使用机械支撑或合适的保持增益。

程序会拒绝 NaN/Inf、负增益、超出驱动编码范围的命令。位置和速度范围来自当前
DM4310 / RS01 / RS05 驱动实现；实际机械限位仍需按机械结构自行收紧。

## 反馈和故障判断

`status` 会显示 7 个槽位最近一次 `motor_state`、接收年龄和链路统计。`fault`
非零表示电机反馈报告故障。`link_stats` 中的 `crc/cobs/length/field/route/drop`
正常应长期为 0；非零时先停止运动并检查 USB 端口、协议版本、CAN 接线和反馈
路由。协议没有共享时钟，所以 `rx_age_ms` 是主机看到的 USB 帧年龄，不是严格
的 CAN 延迟。

构建只依赖 macOS 自带 C/C++ 编译器和仓库里的 `third_party/nanocobs`：

```sh
make clean all
./usb_link_test --help
```
