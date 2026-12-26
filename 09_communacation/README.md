# ROS 2 整车运行与验证

仓库根目录是一个 ament_cmake 包 `pathsentry`。应用、驱动与测试均使用 C/C++，ROS 2 接口由 rosidl 生成。双目预览使用 [stereo.launch.xml](launch/stereo.launch.xml)，单目回归使用 [pipeline.launch.xml](launch/pipeline.launch.xml)。原训练、量化和独立性能评测可以继续单独使用。

## 双目与 C10B 只读联调

X5 需要 OpenCV 开发库（core、imgproc、imgcodecs、calib3d、video）和 ROS 2 Humble 的 nav_msgs、tf2_msgs。使用下方部署命令更新源文件。下列命令从 X5 的 `/opt/cv_pipeline/ros2` 执行，硬件任务必须逐个运行。

| 命令 | 动作 |
|---|---|
| `make test` | 构建、安装并运行 CTest，使用合成图、虚拟串口及历史数据回放 |
| `make test-course` | 域 86 运行[直线绕箱与回线闭环](../10_planning/reports/course4_20261226.md)，只接私有虚拟串口 |
| `make stereo-c10b ARGS='line_trial:=true goal_x:=3.5'` | 域 0 预览起步后轴前方 3.5 m 的有限路径。保留实机 mock 标志，不启动控制节点 |
| `./build/test_stereo_sync 15` 或 `./build/test_stereo_sync 10` | X5 专项检查。仅打开双目，每档预热后连续检查 90 对原始时间戳、网络帧一致性和取图延迟 |
| `make check-stereo` | 再跑真实双目、H2、VO、融合和规划，不要求串口 |
| `make check-feedback` | 同上，域 0 只订阅现有服务的 `/c10b/velocity`，额外检查轮速覆盖率 |
| `make stereo` | 域 73 启动双目预览，可订阅 `/pathsentry/control/velocity` |
| `make stereo-c10b` | 域 0 启动双目预览，从现有服务接收反馈，不打开串口 |

双目命令不启动 control_node。其他终端需使用相同域号，在本机启用 ROS 2 环境。查看欧拉偏航可由平面四元数计算 2·atan2(z,w)。

```bash
cd /opt/cv_pipeline/ros2
source /opt/ros/humble/setup.bash
source install/share/pathsentry/local_setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
ros2 topic echo /pathsentry/location/state --once
ros2 topic echo /pathsentry/planning/status --once
```

[定位](../07_location/README.md)包含帧匹配、时间和坐标系说明。[规划](../10_planning/README.md)包含预览接口和停止条件。详见[双目验证](STEREO_REPORT.md)。

## 原单目链路

```mermaid
flowchart LR
  subgraph perception_node
    A[SC132GS / left_camera] -->|camera/frame| B[H2 / h2_inference]
  end
  B -->|perception/result| L[location_mock]
  L -->|location/state| C[c10b_control]
  R[外部速度请求] -->|control/request| C
  C -->|control/status| S[状态监视]
  C -->|可选独占串口| D[C10B]
  D -->|反馈| C
  C -->|control/velocity| V[速度反馈]
```

## 部署和运行

板端环境为 RDK X5、Ubuntu 22.04、ROS 2 Humble、CMake、GNU Make、GCC 11 和板载相机、DNN 开发包。根目录直接调用 CMake 和 ament，无需另装 colcon。编译时使用系统头文件及 `/usr/hobot/lib` 等板载库。模型来自仓库的 `06_deploy/models/h2_raw_head.bin`。无需上传训练数据或主机的 `3rdlibrary`。

在 Mac 仓库根目录更新板端源码，使用已有 SSH 身份或交互输入密码。部署会覆盖目标目录下的同名源文件，不清理其他文件，也不修改 systemd 服务或 CPU/BPU 调频设置。

```bash
cd /Users/xurongtang/workerFolder/cv_pipeline
make deploy
ssh root@192.168.1.12
```

在 X5 运行下列命令。硬件测试和正常运行必须分时使用相机。

```bash
cd /opt/cv_pipeline/ros2
make check-x5
make run
```

| 命令 | 动作 |
|---|---|
| `make deploy BOARD=root@192.168.1.12 REMOTE=/opt/cv_pipeline/ros2` | 主机上传源码、构建文件及模型。示例为默认值 |
| `make build` | 板端 Release 编译并安装至当前目录的 install，默认双任务。内存紧张时加 `JOBS=1` |
| `make test` | 构建并执行 5 项自动化测试，不打开相机或物理串口 |
| `make check-x5` | 先执行 make test，再启动真实相机和 BPU，对照感知、定位和控制来源帧 |
| `make run` | 从 install 启动，默认不打开串口。按 Ctrl+C 退出，任一进程退出时联动关闭其他进程 |
| `make run ARGS='camera:=false'` | 仅启动定位和控制，等待外部感知结果，可用于回放 |

没有 X5 SDK 的 Linux Humble 环境可用 `make test X5=OFF`。板端默认域为 73，限定本机通信。CTest 在域 74 使用进程独立命名空间。另开 X5 终端观察消息时执行以下命令。

```bash
cd /opt/cv_pipeline/ros2
source /opt/ros/humble/setup.bash
source install/share/pathsentry/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
ros2 node list
ros2 interface show pathsentry/msg/Perception
ros2 topic echo /pathsentry/camera/frame --qos-reliability best_effort --once
ros2 topic echo /pathsentry/location/state --qos-reliability best_effort --once
ros2 topic echo /pathsentry/control/status --once
```

正常监视时 `source_frame` 持续更新，`location_fresh=true`、`location_mock=true`、`location_valid=false`、`reason=mock_location`、`serial_active=false`，目标为零。缺少串口反馈就无法确认实际车速。原网页服务使用域 0，不会订阅本工程的速度请求。

## 话题和消息

以下名称均在 `/pathsentry` 下。[topics.hpp](include/pathsentry/topics.hpp) 集中定义相对名称。流数据使用 KeepLast(1)、best effort、volatile，优先处理最新帧。控制状态使用 KeepLast(1)、reliable、volatile。服务使用 ROS 2 默认服务 QoS。

| 话题或服务 | 消息 | 发布者 → 订阅者 |
|---|---|---|
| `camera/frame` | [CameraFrame](msg/CameraFrame.msg) | left_camera → h2_inference，单目 15 Hz，双目可选 10 或 15 Hz |
| `perception/result` | [Perception](msg/Perception.msg) | h2_inference → location_mock，一帧一条 |
| `location/state` | [Location](msg/Location.msg) | location_mock → c10b_control，见[定位协议](../07_location/README.md) |
| `control/request` | geometry_msgs/msg/TwistStamped | 外部指令源 → c10b_control |
| `control/status` | [ControlStatus](msg/ControlStatus.msg) | c10b_control → 监视程序，20 Hz |
| `control/velocity` | geometry_msgs/msg/TwistStamped | c10b_control → 反馈订阅者，有新反馈才发布 |
| `control/arm`, `control/stop` | std_srvs/srv/SetBool、std_srvs/srv/Trigger | 调用者 → c10b_control，见[控制约束](../08_control/README.md) |

**采集与推理**共用一个进程、单线程 executor 和 ROS 2 进程内订阅。类型适配器在本进程附带 VSE 帧所有权，BPU 使用已映射的 NV12 输入。推理结束或旧样本被覆盖后归还缓冲区。单目模式跨进程观察者只收到帧元数据，无法通过发送物理地址、FD 或元数据触发推理。需要跨进程回放时从 `perception/result` 接入。

**感知数据**中 `source.header.frame_id=left_camera_optical_frame`，时间戳取成功拿到图像时的 ROS 时间。相机帧号可跳号。每条结果最多含 100 个 [Detection](msg/Detection.msg)，类别依模型，坐标是 960×832 输入中的 xyxy 像素。掩码固定为 240×208，行优先，0 为背景，255 为前景。恢复原图坐标使用 `x_raw=x*1088/960` 和 `y_raw=169+y*942/832`。`infer_ms` 与 `post_ms` 分别表示推理及后处理耗时。

## 测试和排查

- `protocol` 验证串口编解码、有符号速度、异常值和坏帧重同步。`controller` 使用 Linux PTY 验证使能和反馈超时。`workers` 验证旧部署的异步写盘、日志及排空。
- [pipeline.cpp](tests/pipeline.cpp) 中 `ros_mock` 用合成框和非空掩码检查跨进程订阅、帧来源和使能拒绝。`ros_serial` 启动真实控制节点并连接 PTY，检查零速、转弯字节、速度反馈、过期指令、断流和停车。有效位姿只由独立测试进程在测试命名空间内构造。
- `make check-x5` 额外采样至少 150 帧，要求至少 135 个相同帧号贯通三段，检查对应时间戳、掩码、检测框范围和 mock 联锁。采集到控制状态的时间包含推理、跨进程传输和等待下一次 20 Hz 状态发布。详见[板端实测](TEST_REPORT.md)。
- 感知启动失败时先检查 SC132GS、host 0、设备树、模型和是否有旧采集进程。连续 10 次取帧失败会报错退出。若看不到话题，检查终端所用的域号和安装环境。若一直 `location_timeout`，逐段观察上表三条上游话题。
