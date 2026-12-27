# 09 · ROS 2 消息、运行模式与整车联调

本模块约定每帧数据的来源和时间，连接采集、推理、定位、规划与控制。仓库根目录对应一个 `ament_cmake` 包 [pathsentry](../package.xml)。[msg](msg) 存放接口定义，[launch](launch) 组织预览与分项试验，[tests](tests) 验证节点之间的消息和控制条件。目录名沿用工程现有拼写 `09_communacation`。

## 运行模式

| 入口 | 默认 ROS 域 | 命名空间 | 运行内容 |
|---|---:|---|---|
| `./run_auto_driving --target_dis_m 3 --inspect` | 0 | `/pathsentry/auto` | 实车静止检查，只读反馈，发布地图和局部路径 |
| `./run_auto_driving --target_dis_m 3` | 0 | `/pathsentry/auto` | **会申请使能并实际行驶**，对接已有 C10B 服务。[现场要求](../10_planning/AUTO_DRIVING.md#现场操作) |
| `make stereo-c10b` | 0 | `/pathsentry` | [双目预览](launch/stereo.launch.xml)，只读 `/c10b/velocity`，不启动驱动 |
| `make stereo` | 73 | `/pathsentry` | 同一双目预览，可订阅 `control/velocity`。反馈缺失时保留视觉预览 |
| `make run` | 73 | `/pathsentry` | [单目回归](launch/pipeline.launch.xml)，感知 → 模拟定位 → 监视控制状态，默认串口为空 |
| [distance.launch.xml](launch/distance.launch.xml) / [return60.launch.xml](launch/return60.launch.xml) | 使用终端环境，接本车反馈时为 0 | `/pathsentry/distance` / `/pathsentry/return60` | 独立的距离及短程预览，启动文件自身不发车 |
| `make test-auto` / `make test-course` | 83 / 86 | 隔离域及私有伪终端 | 自动行驶回归 / 单次绕箱闭环仿真 |

`./run_auto_driving --map` 只启动 [HTTP 监看服务](../11_visualization/README.md)，无需 ROS。浏览器连接地图服务即可，ROS 2 使用 `ROS_LOCALHOST_ONLY=1`。域号相同仍需核对话题前缀。

## 自动任务的输入输出

下表中的相对名称位于 `/pathsentry/auto/`。带前导 `/` 的绝对名称直接使用。`auto_node` 内部调用建图、规划和跟踪函数，运行此模式无需另起 `planner_node`。

| 话题或服务 | 类型 | 发送方 → 接收方 | 关键内容 |
|---|---|---|---|
| `camera/frame` | [CameraFrame](msg/CameraFrame.msg) | 左目采集 → H2 推理 | 帧号、硬件时间、ROS 采集时间。实际 VSE 缓冲区在进程内传递 |
| `camera/stereo` | [StereoPair](msg/StereoPair.msg) | 双目采集 → `visual_node` | 左目来源、右目时间和帧号、两幅 640 × 544 灰度图 |
| `perception/result` | [Perception](msg/Perception.msg) | H2 → `visual_node` | 同一左目来源、[检测框](msg/Detection.msg)、掩码和耗时 |
| `location/visual` | [Visual](msg/Visual.msg) | `visual_node` → `fusion_node` | 前后帧关联、后轴运动增量和跟踪质量 |
| `/c10b/velocity` | `geometry_msgs/TwistStamped` | C10B 服务 → `fusion_node` | 反馈时间、车体前向速度和偏航角速度 |
| `location/state` | [Location](msg/Location.msg) | `fusion_node` → `auto_node` | `odom` 下的后轴位姿、协方差、来源帧、有效性标志 |
| `perception/obstacles` | [Obstacles](msg/Obstacles.msg) | `visual_node` → `auto_node` | `base_link` 中最多 1,024 个占用点、光心、最多 160 条视线及 `observed` |
| `location/local_map`、`planning/path` | `nav_msgs/OccupancyGrid`、`nav_msgs/Path` | `auto_node` → 观察端 | 同次规划使用的原始地图与当前可执行局部路径 |
| `location/path`、`tf` | `nav_msgs/Path`、`tf2_msgs/TFMessage` | `fusion_node` → 观察端 | 已走轨迹及 `odom → base_link`，此模式将 `/tf` 重映射到 `/pathsentry/auto/tf` |
| `/c10b/status` | `std_msgs/String` | C10B 服务 → `auto_node` | [JSON 底盘状态](../08_control/include/c10b/bridge_status.hpp)，包括开关、控制权、速度、回读和帧计数 |
| `/cmd_vel` | `geometry_msgs/Twist` | `auto_node` → C10B 服务 | 行驶模式独占的速度指令 |
| `/c10b/arm`、`/c10b/stop` | `std_srvs/SetBool`、`std_srvs/Trigger` | `auto_node` 调用 C10B 服务 | 使能、停车。只读检查不创建这两个客户端 |

## 通信原理与技术路线

### 从图像到同帧定位

1. **保留来源。** [采集与推理](../06_deploy/ros2/perception_node.cpp)在同一进程运行。类型适配器传递 VSE 帧所有权，H2 使用已映射的 NV12 输入。推理完成或旧样本被覆盖后归还缓冲。跨进程订阅 `camera/frame` 只拿到元数据。
2. **区分时钟。** `hardware_timestamp` 用于核对传感器配对和先后顺序。双目模式按 VIN 帧龄从 ROS 当前时间回推 `header.stamp`，以便与轮速对齐。硬件计数不能直接作为 Unix 时间。
3. **先关联深度，再关联位姿。** [视觉节点](../07_location/src/visual_node.cpp)只把来源相同的视差和 H2 结果合并。融合节点在视觉对应的时间区间内积分轮速。[控制端](../08_control/src/auto_node.cpp)按采集时间配对 `Location` 和 `Obstacles`，再检查来源帧号、硬件时间递增、坐标系、有效性和 250 ms 时效。
4. **限制积压。** [latest()](include/pathsentry/topics.hpp)采用 KeepLast(1)、best effort、volatile。视觉节点的 H2 输入队列深度为 8，自动任务的位姿与障碍订阅深度为 4，均为 best effort。地图和路径发布深度为 1。传感器允许跳帧，失效或过期观测不能继续授权行驶。

H2 每帧最多返回 100 个检测框，坐标为 960 × 832 输入中的 xyxy 像素。掩码为 240 × 208，行优先，背景 0、前景 255。按当前裁剪恢复原图时使用 `x_raw = x × 1088 / 960` 和 `y_raw = 169 + y × 942 / 832`。`infer_ms` 与 `post_ms` 分别记录推理和后处理耗时。

### 进程与控制边界

[自动任务](../08_control/src/auto_sensors.hpp)优先独占相机。若原距离预览的 `camera/stereo` 与 `perception/result` 各有一个发布者，可复用其双目与 H2 数据。自动任务仍创建自己的定位、深度和地图，退出时只回收自己启动的进程。

常规双目预览由 `planner_node` 发布 `planning/path`、`planning/status` 和 `planning/preview`。旧版单目回归走 `perception/result → location/state → control/status`。独立 `control_node` 收到的 `control/request` 是带时间戳的速度请求，输出 [ControlStatus](msg/ControlStatus.msg)，其服务是 `control/arm` 和 `control/stop`。切勿把这些名称与自动任务使用的 `/cmd_vel` 和 `/c10b/*` 混用。

## 构建与部署

板端使用 RDK X5、Ubuntu 22.04、ROS 2 Humble、C++17、GNU Make、CMake、OpenCV 开发库、RapidJSON 头文件及 X5 相机与 DNN 开发包。ROS 依赖见 [package.xml](../package.xml)，构建目标见 [CMakeLists.txt](../CMakeLists.txt)。自动任务复用本车的 `c10b.service`，虚拟底盘测试还依赖 `/opt/c10b_control` 中的程序。地图服务使用系统 Python 3 标准库。

在开发机仓库根目录选择目标工作目录。`make deploy` 默认更新 `/opt/cv_pipeline/ros2`，下面显式指定自动行驶目录。上传操作会替换同名源码、消息和模型，不清理其他文件，也不修改 systemd 服务。

```bash
make deploy BOARD=root@192.168.1.12 REMOTE=/opt/auto_driving
```

随后在 X5 上构建。`make auto` 编译并安装到当前目录的 `install`，再将可执行入口复制到工作目录。修改消息后应一起重建发布者和订阅者，尤其要核对 `Obstacles` 的视线字段。

```bash
cd /opt/auto_driving
make auto
source /opt/ros/humble/setup.bash
source install/share/pathsentry/local_setup.bash
ros2 interface show pathsentry/msg/Obstacles
ctest --test-dir build -N
```

常规编译和安装使用 `make build`，内存紧张时追加 `JOBS=1`。无 X5 SDK 的 Linux Humble 环境可用 `make test X5=OFF` 运行通用测试，板端专用程序不在该配置内。

## 只读观察与排查

在 X5 的另一个 Bash 终端加载与被观察进程相同的安装目录。以下命令只观察正在运行的自动任务。`--inspect` 通过后很快退出，结束后可在网页查看末帧。

```bash
cd /opt/auto_driving
source /opt/ros/humble/setup.bash
source install/share/pathsentry/local_setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
ros2 topic list
ros2 topic info /pathsentry/auto/location/state --verbose
ros2 topic echo /pathsentry/auto/location/state --qos-reliability best_effort --once
```

| 现象 | 优先核对 |
|---|---|
| 有图像但无地图 | 核对模式、域号和命名空间。常规预览不发布自动任务的 `local_map`。检查两路 `source_frame`、`header.stamp` 及 `observed` |
| 话题存在但订阅不到 | 用 `ros2 topic info --verbose` 查看 QoS，传感器观察端选 best effort |
| 普通预览定位无效 | `camera_to_base.yaml` 保留模拟标志。单目监视模式的 `mock_location` 符合预期 |
| 相机启动失败 | 检查设备树、双目 host、H2 模型和其他占用相机的进程。单目回归可用 `make run ARGS='camera:=false'` 等待外部结果 |
| 自动任务报来源冲突 | 检查位置、障碍、轮速及速度指令发布者数量。`--inspect` 要求没有 `/cmd_vel` 发布者 |

## 自测与实测

| 入口 | 覆盖内容 | 已有结果 |
|---|---|---|
| `make test` | CTest。域 74 测 [mock 和虚拟串口](tests/pipeline.cpp)，域 75 测 [双目、规划、轮速冲突](tests/stereo.cpp) | [自动行驶版本记录](../10_planning/reports/auto_driving_x5.txt)中 32 项通过。后续加入 `map_server`，当前列表以 `ctest --test-dir build -N` 为准 |
| `make check-x5` | 真实相机与 BPU、模拟定位、监视控制 | [板端复验](TEST_REPORT.md)中 150/150 帧贯通，15.05 Hz，取帧至控制状态 P50 为 61.23 ms、P99 为 94.58 ms |
| `make check-stereo` / `make check-feedback` | 分别检查双目链路、双目加现有底盘反馈 | [均匀光照静止对照](STEREO_REPORT.md)中 120 帧含 1 帧初始化，119 次跟踪、119 个轮速配对区间，119 次深度结果与 H2 同帧 |
| `make test-course` / `make test-auto` | 试验闭环及自动任务的私有伪终端回归 | [旧版绕箱](../10_planning/reports/course4_20261226.md)与[自动任务用例](../10_planning/reports/auto_driving_x5.txt)分别记录，均使用虚拟运动 |

`check-*` 表中三项硬件检查会打开相机，需与其他取流程序分时运行。相机专项测试 `./build/test_stereo_sync 15` 或 `./build/test_stereo_sync 10` 各检查 90 对原始时间戳、网络帧一致性和取图延迟。上述时延不包括实际车轮响应。
