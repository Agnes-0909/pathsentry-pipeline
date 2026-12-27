# 07 · 双目定位与滚动建图

本模块估计后轴相对起点的运动，并把前视相机观测到的空闲区域和障碍写入地图。[视觉节点](src/visual_node.cpp)和[融合节点](src/fusion_node.cpp)分别给出环境观测与运动估计。[滚动地图](include/ps/local_map.hpp)由 [auto_node](../08_control/src/auto_node.cpp) 在两路消息配对后更新，供[局部规划](../10_planning/README.md)直接查询。

## 坐标系与输入输出

`base_link` 原点在后轴中心的地面投影，随车转动。`odom` 固定在本次启动点，+x 沿起步方向，+y 向左，+z 向上，逆时针偏航为正。长度用米，角度用弧度。每次重启重新建系。长距离运动会积累误差。

自动行驶时，相对话题以 `/pathsentry/auto/` 开头，常规双目预览以 `/pathsentry/` 开头。绝对话题和重映射见[通信说明](../09_communacation/README.md)。

| 方向 | 数据或话题 | 坐标、内容与用途 |
|---|---|---|
| 输入 | `camera/stereo` · [StereoPair](../09_communacation/msg/StereoPair.msg) | 左右目各 640 × 544 灰度图，左目来源帧和两路硬件时间 |
| 输入 | `perception/result` · [Perception](../09_communacation/msg/Perception.msg) | H2 同帧检测框，用于框内测距及深度完整性检查 |
| 输入 | `control/velocity` · `TwistStamped` | 自动模式重映射至 `/c10b/velocity`。取 `linear.x` 与 `angular.z` 做轮速积分 |
| 输入 | [双目标定](calibration/gs130w.yaml)和[车体参数](calibration/return60.yaml) | 基线、内外参、光心相对后轴的位置、轮速比例及车身外廓 |
| 中间量 | `location/visual` · [Visual](../09_communacation/msg/Visual.msg) | 上一帧后轴坐标系中的位移和转角，附跟踪状态、匹配数、内点数和重投影误差 |
| 输出 | `location/state` · [Location](../09_communacation/msg/Location.msg) | `odom` 下的后轴位姿、协方差、采集时间、来源帧和有效性标志 |
| 输出 | `perception/obstacles` · [Obstacles](../09_communacation/msg/Obstacles.msg) | `base_link` 下的几何占用点 `points`、光心 `ray_origin`、视线端点 `rays`、类别与框内测距 |
| 输出 | `location/wheel_odom`、`location/visual_odom`、`location/odom` | 三条 `Odometry` 分别表示轮速、纯视觉和融合里程。`location/path` 保存轨迹窗口，TF 表示 `odom → base_link` |
| 自动模式输出 | `location/local_map` · `OccupancyGrid` | `auto_node` 发布的原始滚动栅格，未知 −1、空闲 0、障碍 100 |

## 原理与技术路线

### 1. 从双目图像恢复深度

[立体校正](src/stereo.cpp)让左右图的对应点接近同一行。[深度模块](src/depth.cpp)在 320 × 272 图像上做 SGBM，校验纹理、左右相关性和反向匹配。视差换回 640 × 544 尺度后，以 `Z = fx × B / d` 计算光轴深度，再转换到后轴坐标系。低纹理和歧义匹配不提供空闲证据。

前方 2.5 m 内、离地 4.5～50 cm 的点按 7.5 cm 网格聚合，每组至少 5 个支持点才输出占用点。另取每个采样列第二远的有效低位点作为视线端点，减少单个远处误匹配的影响。几何占用和检测框测距分开处理，分割掩码不直接清空地图。

### 2. 从相邻帧估计后轴运动

视觉里程计先在同一行的 3–100 px 视差范围内用 9×9 零均值归一化互相关搜索，拒绝低纹理和相似的多峰候选。再用双向二维 LK 细化左右目对应点，允许纵向移动以保留真实的垂直残差。相邻帧使用双向金字塔 LK。三角化上一帧特征后，以 PnP RANSAC 和 LM 求解位姿，逆变换并把旋转中心移到后轴。限制图像覆盖、内点比例、重投影误差、物理增量和时间间隔。失败不积分虚假位移。纯视觉断段后可能漏掉真实移动，此时轨迹只用于观察。

### 3. 把轮速和视觉对齐到同一时段

轮速按照实际反馈时间梯形积分，采用圆弧模型并插值到相机采集时刻。间隔超过 250 ms 分段，外推最多 100 ms。融合以轮速增量作先验，对同区间的视觉增量做创新检验和卡尔曼更新，再用 SE(2) 雅可比传播位姿协方差。持续零速且视觉创新通过时应用静止约束。速度缺失时保留纯视觉结果，视觉失败时可用轮速短时推算。相机停止则融合停止更新，轮速话题仍可独立观察。协方差模型为工程初值，尚未实车拟合。

[融合实现](include/ps/odometry.hpp)还检查持续零轮速与视觉运动的冲突，以及不符合最小转弯半径的轮速。冲突锁定后，当前运行期内不再将轮速用于融合，独立轮速里程仍可用于诊断。控制端同时检查 `valid`、`tracking`、`wheel_available`、`!vision_rejected`、`!is_mock` 和消息年龄。即便仍能绘制轨迹，定位断段后也不能直接恢复控制。

### 4. 用位姿把新观测写入地图

1. 按采集时刻和来源帧号配对。对同一帧的光心、射线终点及占用点应用后轴的平面旋转和平移。
2. 地图按 5 cm 分格，沿 x 轴 80 格、沿 y 轴 40 格。窗口围绕后轴移动，重叠区域保留原格值，移出窗口的记录丢弃，新进入的格子为未知。
3. 只更新视线经过的格子。当帧命中优先。射线遇到历史障碍时截断，旧格需要连续 4 帧符合条件的低位射线证据才会清除。障碍离开镜头后仍可影响绕行。
4. 输出原始格值，同时为碰撞检查生成禁行区域。未知和窗口外区域禁入，启动时车体自身占用的未知格例外。规划时另加车身和障碍余量，见[规划检查](../10_planning/README.md#滚动规划原理)。

## 自测与实测

| 场景 | 记录 | 如何理解 |
|---|---|---|
| [双目手推直线](reports/straight_20261226.md) | 卷尺前进 1 m 时纯视觉为 +1.0157 m，独立倒退 1.5 m 时为 −1.5123 m | 验证方向与纵向尺度。人工读尺没有提供横向、航向真值 |
| [轮速比例对照](reports/wheel_20261226.md) | 前进、后退各 1 m，原始绝对里程之和 1.9413 m，线速度系数取 1.03023 | 标定与回放用了同一批样本，角速度系数仍为 1 |
| [双目静止联调](../09_communacation/STEREO_REPORT.md) | 遮挡直射阳光后，120 帧中首帧初始化，119 帧跟踪、119 个轮速区间可用 | 静止约束会压制漂移。直射光场景曾出现近场误报 |
| [低速纠偏](reports/return60_20261226/README.md) | 融合、纯视觉、轮速分别估计前移 57.61、56.21、58.43 cm | 三条曲线来自同一车辆，融合结果依赖另外两路 |
| [地图回归](../09_communacation/tests/rolling.cpp) | 覆盖盲区、窗口移动、遮挡记忆、连续清除和网页格值编码 | 可用合成射线复现，不需要启动车辆 |

![同一次短程实车纠偏中三种里程计的横偏与航向](reports/return60_20261226/trajectory.svg)

在已构建的 ROS 2 工作目录执行以下离线测试。`rolling` 还会做局部规划和回线仿真。

```bash
source /opt/ros/humble/setup.bash
source install/share/pathsentry/local_setup.bash
ctest --test-dir build -R '^(navigation|wheel_replay|stationary_replay|straight_replay|rolling)$' --output-on-failure
```

## 标定配置与诊断

[配置选择](include/ps/ros_util.hpp)区分常规预览和实车任务。预览使用 [camera_to_base.yaml](calibration/camera_to_base.yaml) 的 `mock: 1`。自动行驶在 `/pathsentry/auto` 下以 `distance_trial:=true` 加载 [return60.yaml](calibration/return60.yaml)，使用本车参数与 240 mm 前界。两套配置不能直接互换。[左右转实测](reports/left_after_update_20261226/README.md)记录了转向不对称，[30 cm 手推对照](reports/push30_20261226.md)记录了前方存在参考物时的测距偏差。

需要复测时，在 X5 工程目录构建 `cmake --build build --target odometry_log`。加载 ROS 2 和本包环境后，可在运行 `make stereo-c10b` 的同一 ROS 域用 `ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 ./build/odometry_log > build/odometry.csv` 只读记录速度、视觉增量及三种里程。此程序不打开串口、不记录图像。直接接收串口的 `feedback_off` 需单独构建，仅限观察者在场、开关 OFF、设备独占且已有服务可恢复的情况，不能和串口驱动并行。

### 相机标定与采集

[gs130w.yaml](calibration/gs130w.yaml) 来自这台无 IMU 的 GS130W(I)。RDK X5 上的 [read_gs130w](tools/read_gs130w.cpp) 按 SZYGSJKJ 格式读取 EEPROM，检查标识、头部校验和及尺寸，把平移从毫米转成米。更换相机后，先退出采集，在板端导出到独立文件核对。

```bash
cd /opt/cv_pipeline/ros2
./build/read_gs130w /dev/i2c-4 > build/gs130w-check.yaml
diff -u 07_location/calibration/gs130w.yaml build/gs130w-check.yaml
```

新参数核实后在 Mac 源仓库替换文件并部署。程序检查基线范围 70–90 mm、平移方向、旋转矩阵和畸变模型。标定图是 1280×1088 顺时针旋转 90° 后的图像，两镜头各 8 个畸变系数。本机基线 79.969 mm。双目模式中 host 2 对应几何左目，host 0 对应右目。单目模式保留原 host 0。不能根据历史目录名推断左右。

左目 VSE 通道 0 仍给 H2 提供 960×832 的原裁剪 NV12，通道 1 和右目通道 1 输出全视场灰度，旋转后各为 640×544。相同左目硬件时间戳和帧号、左右时间差不超过 1 ms 才发布。本机 VIN 的 `ts_src=0` 与 `CLOCK_MONOTONIC_RAW` 在同一时间基准上运行。[相机节点](../06_deploy/ros2/perception_node.cpp) 用原始单调时钟计算图像经过的时间，从 ROS 当前时间减去这一时长，再对齐轮速。系统校时时 `CLOCK_MONOTONIC` 和原始硬件计数会产生偏差。外部节点不能把硬件时间戳直接当成 Unix 时间。

[stereo.cpp](src/stereo.cpp) 先立体校正，再使用共享虚拟内参 fx=fy=285 px、cx=319.5、cy=271.5。原内参和畸变仍用于生成映射。正视差 d 对应光轴深度 Z=fx·B/d。变换包含左目到双目中点偏移及相机到后轴的转动和平移。[camera_to_base.yaml](calibration/camera_to_base.yaml) 中双目中点前移 200 mm、离地 100 mm、下俯 0°。俯角向下为正，镜头高度从地面起算。光心左右各约 40 mm 的偏移由双目标定计算，安装参数只填双目中点。车体采用 R3 mini 参考几何。横向偏移、偏航、横滚暂置零，融合节点对输入的轮速线速度乘 1.03023，偏航角速度系数保持 1。常规预览保持 `mock: 1`，详见[参数来源和验证](calibration/GEOMETRY.md)。

在窗边明暗反差较大的场地，左右 ISP 独立自动曝光会导致两路 VIN 时间戳分离。双目采集先预热五次，随后若首次取到的两幅灰度图时间差超过 0.5 ms，让右目跟随左目的曝光及增益，直至本次取流结束。曝光改变对后续图像生效，当前帧仍按原始时间戳做 1 ms 检查。设置失败会停止提供双目数据。单目流程不调整曝光。

传感器 30 Hz，双目启动参数 `stereo_hz` 可选 10 或 15 Hz。若已配对的帧在 VSE 出队时已超过一个传感器周期（约 33.3 ms），同时释放网络裁剪帧及左右灰度帧并重新配对。每次取图最多替换三组，避免无界等待。最后一组仍保留实际采集时间，后续时效检查照常生效。[延迟实测](../10_planning/reports/preview_timing_20261226.md)包含两档对照。

### 现场深度检查

在相机预览所在的 ROS 域，用 `cmake --build build --target stereo_snapshot -j1` 构建[单次抓图程序](tools/stereo_snapshot.cpp)。运行 `./build/stereo_snapshot build/check`，得到 `build/check-left.pgm`、`build/check-right.pgm` 和帧号、采集时间、图像年龄、左右硬件时间。相同前缀会覆盖旧图。程序只订阅预览的双目话题，要求单一发布者，采集时间晚于启动，年龄小于 250 ms，左右相差不超过 1 ms。6 秒内没有合格帧会报错。只在程序成功后查看本次输出。

定位正常时，前方仍可能缺少测距信息。视觉节点每隔约 3 秒记录一次投影计数。全视场有效范围内的点数 `supported` 至少要有 300，中央区域（横向 ±28 cm、高度 −10 至 40 cm）的 `centre` 至少要有 35。检测框内部有效点不足 6 个时计入 `unranged`。只要有无法测距的检测框、上述点数不足或障碍格数超过 1024，规划就不能把这一帧当作有可靠深度的场景。日志为抽样，逐帧结果以 `perception/obstacles.observed` 为准。

### 后轴横向运动检查

低速、无侧滑的阿克曼底盘按近似圆弧前进或倒退时，后轴中心的位移弦线平行于该段中间航向。对已转换到后轴中心的 PnP 增量，计算 `dy·cos(Δyaw/2) − dx·sin(Δyaw/2)`。绝对值超过 8 mm 时本帧跟踪失效，规划预览归零，该帧不作为轮速冲突证据。

这一暂定阈值适用于当前低速地面场景。[四段直行试验](../08_control/reports/segments_20261226.md)中 205 帧的最大横向残差约 5.7 mm。两次静止预检中，车轮反馈为零，视觉却分别出现最大 14.1 和 20.7 mm 的单帧横移。具体成因尚未确定。侧滑、搬动车身或相机松动也可能触发保护。发生此类情况应检查起点和安装。

`stationary_replay` 使用[两次冲突附近的 80 个后轴增量](reports/stationary_20261226.csv)，按每个增量合成三维点及其图像投影，重新测试 PnP 和融合。该文件记录的是增量，非绝对位置。测试同时覆盖合法转弯、正反向移动与持续零轮速的矛盾。

## 历史回放

在挂载了数据集的 Linux ROS 2 构建目录，从仓库根目录执行。X5 部署不上传历史图像。该批采集数据目录与物理左右相反，因此最后一个参数用 `swap`。

```bash
./build/stereo_replay 07_location/calibration/gs130w.yaml \
  07_location/calibration/camera_to_base.yaml 01_data/dataset build/trajectory.csv 0 9104 swap
```

程序按硬件时间排序，略过坏图和超时差的配对。每次丢失都会开始新 segment 并重置该段原点。比较里程时禁止跨段连线。更多数据见[验证记录](../09_communacation/STEREO_REPORT.md)。
