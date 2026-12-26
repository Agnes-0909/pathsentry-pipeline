# 08 C10B 控制

[C++17 串口驱动](src/controller.cpp)、[帧协议](src/protocol.cpp) 和两个 C++ 回归测试来自原控制目录。新的 [rclcpp 节点](src/control_node.cpp) 在同一个 `pathsentry` 包内直接链接驱动。构建、运行和测试都无需原控制目录。原 Python 绑定、网页控制台和配对服务未移入板端程序。

[Pure Pursuit 跟踪器](include/ps/tracker.hpp) 由规划预览节点调用。双目预览不打开串口，不向 `control/request` 发布。现有电控服务已占用串口时应使用 `make stereo-c10b` 只读反馈。

## 默认行为

`make run` 只监听定位和外部请求并发布状态。`port` 默认为空，程序不打开任何串口，不向旧服务的 `/cmd_vel` 发布数据。即使指定串口，只要定位为 mock 就拒绝使能。位置和检测结果本身不会生成速度目标。规划器或上层控制程序需要单独提供有时间戳的目标。

## 接口和联锁

话题和服务均使用 `/pathsentry/control/` 前缀。速度指令采用阿克曼底盘的车体线速度和偏航角速度。

| 名称 | 类型 | 约定 |
|---|---|---|
| `request` | `geometry_msgs/msg/TwistStamped` | 输入，`header.frame_id=base_link`，使用当前 ROS 时间。建议 20 Hz，`linear.x` 在 ±0.08 m/s 内，`angular.z` 在 ±0.30 rad/s 内，其他轴必须为零 |
| `status` | [pathsentry/msg/ControlStatus](../09_communacation/msg/ControlStatus.msg) | 20 Hz 输出。含来源帧、定位时效、串口连接、开关、使能、停车确认、目标、反馈帧计数和原因 |
| `velocity` | `geometry_msgs/msg/TwistStamped` | 有新有效反馈时发布，`base_link`，以反馈年龄回推接收时刻，5 ms 检查一次更新。含纵向、横向和偏航速度 |
| `arm` | `std_srvs/srv/SetBool` | true 申请使能，false 取消并请求停车 |
| `stop` | `std_srvs/srv/Trigger` | 立即请求零速并取消使能，检查状态确认结果 |

1. 真实定位必须有效、来自 odom → base_link、包含有限坐标和单位四元数，且采集时间距现在小于 250 ms。串口必须已独占打开，物理开关 ON，连续 5 帧静止。满足后仍需显式使能。
2. 只接受使能之后产生且时间戳递增的请求。使能后 250 ms 内要收到首条新命令，之后持续刷新。检查 ROS 时间及单调时钟。定位过期、乱序、无效、指令过期、越界或非有限值均请求停车并解除使能。驱动独立处理反馈超时、坏帧和物理开关。恢复后需重新申请使能。
3. 主动停车可调用 `ros2 service call /pathsentry/control/stop std_srvs/srv/Trigger '{}'`。以 `connected=true`、`armed=false`、`stopped=true` 确认连续 8 帧零速反馈。无反馈时 `stopped=false` 表示无法确认。状态中的 `target` 是请求值，实测速度看 `velocity`。

## 实车边界

**暂缓落地运动。** [串口静默测试](reports/serial_silence_20261226.md)在本车备份的控制中断仿真中复现了失联后保持驱动、开关重新开启时旧指令恢复。实物只做了 OFF 零速对照。[候选保护](firmware/serial_guard.c)仅用于测试，尚未刷入 C10B。不能依靠断开 USB 停车。

当前 X5 的旧 `c10b.service` 仍负责原网页控制台，并可能在重新插入 USB 时自动占用设备。**同一串口只运行一个驱动**。默认监视模式可与旧服务共存。若要切到原生串口模式，先架稳车身、车轮悬空、确认停车并将电机开关置 OFF，再停止旧服务、核实 USB 设备身份与路径。用 `make run ARGS='port:=/dev/ttyACM0'` 指定已确认的端口。打开后驱动会周期性发送零速帧。该例中的设备名只作示意。

本节点按指定路径打开串口，未开启自动重连。打开失败会退出，断线后先检查实际停车状态和设备再重启。串口参数为 115200、8N1。电控固件应已有原项目的有符号速度和串口修复。USB 断开或 X5 掉电时软件可能无法送达停车帧。现场必须有人可立即关断电机电源。[悬空测试](reports/stand_20261226.md)已确认本车前进时正角速度向左、负角速度向右，停车回正。尚未验证落地运动。

## 悬空台架测试

[台架客户端](tests/c10b_bench.cpp)只面向已有的 X5 `c10b.service`。程序通过 ROS 2 状态、速度话题和使能、停车服务完成单次测试。它不打开串口，不改变定位联锁，不接收规划结果。默认构建、安装、启动及 CTest 都不会运行实车客户端。

在板端工程目录下执行以下命令可单独构建并运行[虚拟串口测试](tests/bench_pty.cpp)。需要 RapidJSON 头文件、ROS 2 Humble 和已安装的 C10B 服务程序。模拟程序用域 83 和新建的伪终端运行服务副本，测试开关关闭时拒绝运动、主动停车、指令超时和两个转向符号，并逐帧核对实际串口字节。

```bash
source /opt/ros/humble/setup.bash
source /opt/c10b_control/setup.bash
cmake --build build --target bench_pty -j1
./build/bench_pty
```

实物测试仅适用于有人看护、支架牢固、全部轮胎离地、转向机构周围无干涉、能从安全位置随时切断电机电源的台架。先确认电机 OFF、串口唯一、没有其他速度发布者和网页操作者。域 0、仅本机通信。检查模式 `--attended-stand off` 只读取状态。其余模式会请求使能并实际转动车轮，禁止将这些模式加入自动启动或批量脚本。

| 单次模式 | 前进速度 / 偏航角速度 | 停车条件 |
|---|---|---|
| `stop` | 0.08 m/s，0 rad/s | 主动调用停车服务 |
| `timeout` | 0.08 m/s，0 rad/s | 仅停止刷新 ROS 指令，观察驱动超时撤销使能 |
| `positive`、`negative` | 0.065 m/s，分别为 +0.15、−0.15 rad/s | 主动调用停车服务，转向方向由车旁观察者核实 |

每次按 50 ms 间隔最多发布 1.6 秒，退出前检查撤销使能、目标归零、连续至少 12 个不同帧的零速样本和驱动停车状态。超时测试期间 X5 和 C10B 之间的串口通信持续正常。它无法验证 USB 中断或 X5 断电后的独立停车。出现异常应立即关闭电机，确认车辆停止后再排查。
