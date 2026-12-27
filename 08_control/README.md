# 08 · C10B 底盘控制与任务执行

本模块把规划器给出的局部路线转换成底盘可执行的速度指令，持续检查定位、深度、指令回读和车辆状态，负责使能、停车及到站确认。

| 入口 | 谁持有串口 | 用途 |
|---|---|---|
| [run_auto_driving](src/run_auto_driving.cpp) → [auto_node](src/auto_node.cpp) | 本车已有的 `c10b.service` | 单次定距任务。`--inspect` 只读取反馈和传感器，`--map` 只启动网页 |
| [control_node](src/control_node.cpp) | 指定端口后由[本仓库原生驱动](src/controller.cpp)独占 | 独立串口联调和 ROS 回归。`make run` 默认端口为空，模拟定位拒绝使能 |
| [bench_pty](tests/bench_pty.cpp) | 域 83 的服务副本打开私有伪终端 | 用模拟车辆核对实际串口字节、反馈与故障停车 |

**同一物理串口只能有一个驱动。** 执行自动任务时由 `c10b.service` 保持连接，无需另外启动 `control_node`。其他测试程序及其独立条件见[台架和分项试验](TRIALS.md)。

## 自动任务的输入与输出

| 方向 | 接口 | 内容 |
|---|---|---|
| 输入 | `--target_dis_m` | 目标为后轴在起始方向的位移，单位 m，范围 1.0～5.5 |
| 输入 | `/pathsentry/auto/location/state`、`/pathsentry/auto/perception/obstacles` | 同一采集时刻的融合位姿、车体坐标下的障碍及视线。见[定位与建图](../07_location/README.md) |
| 输入 | `/c10b/status` · `std_msgs/String` | [解析 JSON](include/c10b/bridge_status.hpp)，取得物理开关、连接、控制权、反馈帧号、实际轮速和目标回读 |
| 输入 | `/c10b/velocity` · `TwistStamped` | 供融合节点对齐视觉和轮速。执行端另核对发布者数量 |
| 内部 | [LocalPlan](../10_planning/include/ps/rolling_planner.hpp) | 路径点、可行弧长、制动需求、速度、终点及超时标志 |
| 输出 | `/cmd_vel` · `Twist` | `linear.x` 为 m/s，`angular.z` 为 rad/s。向左为正，向右为负 |
| 服务调用 | `/c10b/arm` · `SetBool`、`/c10b/stop` · `Trigger` | 申请软件使能，请求零速及解除使能。程序不操作物理开关 |
| 观测与结果 | `location/local_map`、`planning/path`、[网页数据](../11_visualization/live/map_feed.cpp)、终端 | 发布自动命名空间下的地图与局部路径，记录检查、到站或中止结果 |

## 技术路线

### 从启动到连续发令

1. **建立任务。** [启动器](src/run_auto_driving.cpp)设置本机 ROS 域 0，程序用进程锁防止重复启动。[传感器管理器](src/auto_sensors.hpp)启动新的定位与深度处理。如果已有匹配的距离预览，可复用其双目及 H2 原始来源。新任务重新建立坐标和地图。
2. **静止预检。** [静止条件](include/ps/inspection_gate.hpp)要求开关状态不变、未使能、控制权空闲、目标和反馈归零。行驶要求开关 ON。预热最多 12 s，要求至少 5 条连续有效规划，底盘帧计数至少增加 10，且[同帧观测窗口](include/ps/arc_depth_window.hpp)覆盖至少 1 s。静止预热期允许重新累计，申请使能后不允许。
3. **取得控制权。** `--inspect` 在此之前退出，既不创建速度发布者，也不创建使能或停车客户端。行驶模式申请使能，确认 `armed`、`owner=ros`、速度为零且端点唯一。
4. **跟踪路线。** [Pure Pursuit](include/ps/tracker.hpp)取前视 0.18 m 的路径点，转换到后轴坐标系，以 `κ = 2y / (x² + y²)` 求曲率。[左右转补偿](include/ps/steering_fit.hpp)依据短弧测量修正角速度。请求线速度为 0.08 m/s，角速度限制为 ±0.15 rad/s，每次变化不超过 0.06 rad/s。
5. **检查并发布。** 约每 50 ms 刷新速度。每轮用最新轮速复核[可用制动空间](../10_planning/README.md#制动距离与可行长度)，检查指令回读、车轮响应和控制权。传感器有新数据时重新规划。行驶中发现近场障碍、位姿或深度失效、反馈过期、控制权丢失或路线不足，立即进入中止流程。

### 到站与中止

目标为 `D` 米。后轴到达 `x ≥ D − 0.03` 时请求停车，原始轮速累计里程达到 `D + 0.70` 米或发令时间达到 `15D + 10` 秒会触发中止。对 3 m 任务，三项分别为 2.97 m、3.70 m 和 55 s。

| 终端信息 | 判定与下一步 |
|---|---|
| `ready` / `PASS INSPECT` | 显示可行长度、最低长度和预热次数。只对检查时的环境有效 |
| `PASS automatic distance` | 停车确认阶段至少经过 1.4 s，连续至少 12 个新反馈帧满足空闲、解除使能、目标及反馈为零，底盘报告停稳。还需有效观测、行驶反馈、x 误差 −3～+5 cm、横偏 ≤5 cm、航向误差 ≤5° |
| `abort` / `FAIL` | 执行时发生异常会先尝试发零速并调用停车服务，再报告原因。`stop_ack=1` 只表示收到服务成功回执。现场仍需确认停稳。进程不会自动再次起步 |

按 Ctrl+C 可请求停车。独立急停和现场看护要求见[现场操作](../10_planning/AUTO_DRIVING.md#现场操作)。当前实测尚未独立标定落地制动距离。

## 自测与实测

在 X5 自动行驶工作目录执行以下测试，可验证控制逻辑而不驱动实车。`make test-auto` 依赖本机安装的 C10B 服务程序及其环境脚本。

```bash
cd /opt/auto_driving
make test-auto
source /opt/ros/humble/setup.bash
source install/share/pathsentry/local_setup.bash
ctest --test-dir build -R '^(protocol|controller|inspection_gate|ros_serial|serial_guard)$' --output-on-failure
```

| 试验 | 结果 | 验证范围 |
|---|---|---|
| [虚拟串口回归](../10_planning/reports/auto_driving_x5.txt) | 一轮 7 组通过。3 m 双箱终点 x = 2.9734 m、y = +0.0368 m、航向 −4.29° | 另 6 组注入开关关闭、近障、深度不可用等条件，按 `passed=1` 判断。后续重复绕行仍有中止 |
| [四段实车直行](reports/segments_20261226.md) | 停车请求至连续零速的首帧为 395～493 ms，期间原始轮速积分 1.88～2.13 cm | 含反馈延迟，不能直接作为实际刹车距离 |
| [架空停发复测](reports/guard_stand_20261226.md) | 停止串口写入后约 396 ms 开始连续零速反馈 | 本车固件、车轮悬空，未测着地滑行 |
| [短程闭环纠偏](../07_location/reports/return60_20261226/README.md) | 160 次速度更新，融合估计前进 57.61 cm，完成停车及解除使能 | 只验证短程纠偏 |
| [3 m 实车绕箱](../docs/media/x5-drive-20261227.mp4) | 末次采样 x = 2.741 m，任务状态为 `aborted` | 未满足到站条件。网页只保存采样状态，具体中止原因需对照终端日志 |

## 只读建图与路线检查

当前任务在 `/opt/auto_driving` 下执行 `./run_auto_driving --target_dis_m 3 --inspect`。旧版 `distance.launch.xml` 对应的 `idle`、`route` 和 `watch` 检查见[分项试验](TRIALS.md#只读建图与路线检查)。两套入口采用不同的话题和检查条件。

## 独立串口驱动与旧版控制接口

以下 `/pathsentry/control/*` 接口属于 `control_node`。原生驱动通过[协议编解码](src/protocol.cpp)写入 11 字节命令，读取 24 字节反馈。速度按千分之一单位编码为有符号 16 位数，接收端核对帧头、帧尾和异或校验，坏帧后重新同步。

### 独立驱动的默认行为

`make run` 只监听定位和外部请求并发布状态。`port` 默认为空，程序不打开任何串口，不向旧服务的 `/cmd_vel` 发布数据。即使指定串口，只要定位为 mock 就拒绝使能。位置和检测结果本身不会生成速度目标。规划器或上层控制程序需要单独提供有时间戳的目标。

### 接口和联锁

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

### 单次绕箱控制链

控制节点的 `line_trial` 默认为 false。单次模式只订阅同命名空间内的 `planning/trial_command`，不接收普通 `control/request`。规划器在单次模式且标定为非 mock 时才创建该发布者。仍需独立申请使能，检查起点、唯一指令源和定位源、视觉与轮速配对、连续 5 条有效指令及原有时效条件。停止指令、超时或失效后解除使能，同一进程不允许再次起步。95 秒为试验超时上限。

[单次闭环测试](../09_communacation/tests/trial_ros.cpp)仅在私有伪终端模拟底盘，独立标定不会写入实车配置。详见[现场静止预览与虚拟运动记录](../10_planning/reports/course4_20261226.md)。

### 串口独占与固件保护

默认监视模式保持模拟定位联锁。[原固件仿真](reports/serial_silence_20261226.md)复现了失联后保持驱动、开关重新开启时旧指令恢复。已将[失联停车保护](reports/guard_20261226.md)写入本车 C10B，整片读回、重启和实物 OFF 零速静默测试通过。[架空带速复测](reports/guard_stand_20261226.md)中，停止写串口约 396 ms 后开始连续收到零速反馈。未测落地制动距离，不能依靠拔 USB 停车。

本车固件仅允许普通模式的 ROS 阿克曼控制。手柄、蓝牙和板载自主模式不能驱动车轮。控制器断流 36 个周期后撤销输出并锁止。重新起步要求物理开关连续 OFF 至少 10 个控制周期，随后 ON，收到 3 帧间隔足够的零速指令和新的运动指令。X5 仍需独立使能。常规双目预览保留 `mock: 1`。

当前 X5 的旧 `c10b.service` 仍负责原网页控制台，并可能在重新插入 USB 时自动占用设备。**同一串口只运行一个驱动**。默认监视模式可与旧服务共存。若要切到原生串口模式，先架稳车身、车轮悬空、确认停车并将电机开关置 OFF，再停止旧服务、核实 USB 设备身份与路径。用 `make run ARGS='port:=/dev/ttyACM0'` 指定已确认的端口。打开后驱动会周期性发送零速帧。该例中的设备名只作示意。

本节点按指定路径打开串口，未开启自动重连。打开失败会退出，断线后先检查实际停车状态和设备再重启。串口参数为 115200、8N1。电控固件应已有原项目的有符号速度和串口修复。USB 断开或 X5 掉电时软件可能无法送达停车帧。现场必须有人可立即关断电机电源。[悬空测试](reports/stand_20261226.md)已确认本车前进时正角速度向左、负角速度向右，停车回正。已完成一次[有人看护的落地直行短测](reports/straight_20261226.md)，执行固定直行指令，该项测试未启用闭环。
