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

当前 X5 的旧 `c10b.service` 仍负责原网页控制台，并可能在重新插入 USB 时自动占用设备。**同一串口只运行一个驱动**。默认监视模式可与旧服务共存。若要切到原生串口模式，先架稳车身、车轮悬空、确认停车并将电机开关置 OFF，再停止旧服务、核实 USB 设备身份与路径。用 `make run ARGS='port:=/dev/ttyACM0'` 指定已确认的端口。打开后驱动会周期性发送零速帧。该例中的设备名只作示意。

本节点按指定路径打开串口，未开启自动重连。打开失败会退出，断线后先检查实际停车状态和设备再重启。串口参数为 115200、8N1。电控固件应已有原项目的有符号速度和串口修复。USB 断开或 X5 掉电时软件可能无法送达停车帧。现场必须有人可立即关断电机电源。物理转向正负对应和落地行驶尚未在本次测试中验证。
