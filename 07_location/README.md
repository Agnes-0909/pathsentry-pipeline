# 双目与轮速定位

[更新后左转实测](reports/left_after_update_20261226/README.md)对比了左右两段完整圆弧。右转半径明显小于左转半径，补偿只用于规划预览，实车控制仍保持联锁。

[30 cm 连续手推对照](reports/push30_20261226.md)记录了相机、轮速和融合里程，包含前方存在参考物时的规划预览与测距偏差。

[轮速手推对照](reports/wheel_20261226.md)中仅采用最后两段 1 m 往返估算轮速线速度系数，前两段仅用于异常回放。持续静止冲突或超出转弯半径约束时，当前运行期不再使用轮速参与融合，`wheel_available` 和 `valid` 保持假，仅提供视觉预览。`location/wheel_odom` 仍发布经比例修正的独立轮速里程，原始反馈见 `control/velocity` 或重映射后的 `/c10b/velocity`。重启定位才会清除异常状态。

需要复测时，在 X5 工程目录构建 `cmake --build build --target odometry_log`。加载 ROS 2 和本包环境后，可在运行 `make stereo-c10b` 的同一 ROS 域用 `ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 ./build/odometry_log > build/odometry.csv` 只读记录速度、视觉增量及三种里程。此程序不打开串口、不记录图像。直接接收串口的 `feedback_off` 需单独构建，仅限观察者在场、开关 OFF、设备独占且已有服务可恢复的情况，不能和串口驱动并行。

[2026-12-26 手推直线实测](reports/straight_20261226.md)记录了静止漂移、分段前进、连续倒退及人工读尺误差的影响。前进 1 m 与卷尺相差 1.57 cm，尚未独立验证横向精度。

启动车辆时，以后轴中心在地面上的投影为 `base_link` 原点。局部平面 `odom` 的 x 轴沿初始车头，y 向左，z 向上，逆时针偏航为正。距离使用米，角度使用弧度。每次重启重新建系。轮速和视觉都属于相对观测，长距离累计误差需要外部参考约束。

## 标定与采集

[gs130w.yaml](calibration/gs130w.yaml) 来自这台无 IMU 的 GS130W(I)。RDK X5 上的 [read_gs130w](tools/read_gs130w.cpp) 按 SZYGSJKJ 格式读取 EEPROM，检查标识、头部校验和及尺寸，把平移从毫米转成米。更换相机后，先退出采集，在板端导出到独立文件核对。

```bash
cd /opt/cv_pipeline/ros2
./build/read_gs130w /dev/i2c-4 > build/gs130w-check.yaml
diff -u 07_location/calibration/gs130w.yaml build/gs130w-check.yaml
```

新参数核实后在 Mac 源仓库替换文件并部署。程序检查基线范围 70–90 mm、平移方向、旋转矩阵和畸变模型。标定图是 1280×1088 顺时针旋转 90° 后的图像，两镜头各 8 个畸变系数。本机基线 79.969 mm。双目模式中 host 2 对应几何左目，host 0 对应右目。单目模式保留原 host 0。不能根据历史目录名推断左右。

左目 VSE 通道 0 仍给 H2 提供 960×832 的原裁剪 NV12，通道 1 和右目通道 1 输出全视场灰度，旋转后各为 640×544。相同左目硬件时间戳和帧号、左右时间差不超过 1 ms 才发布。本机 VIN 的 `ts_src=0` 与 `CLOCK_MONOTONIC_RAW` 在同一时间基准上运行。[相机节点](../06_deploy/ros2/perception_node.cpp) 用原始单调时钟计算图像经过的时间，从 ROS 当前时间减去这一时长，再对齐轮速。系统校时时 `CLOCK_MONOTONIC` 和原始硬件计数会产生偏差。外部节点不能把硬件时间戳直接当成 Unix 时间。

[stereo.cpp](src/stereo.cpp) 先立体校正，再使用共享虚拟内参 fx=fy=285 px、cx=319.5、cy=271.5。原内参和畸变仍用于生成映射。正视差 d 对应光轴深度 Z=fx·B/d。变换包含左目到双目中点偏移及相机到后轴的转动和平移。[camera_to_base.yaml](calibration/camera_to_base.yaml) 中双目中点前移 200 mm、离地 100 mm、下俯 0°。俯角向下为正，镜头高度从地面起算。光心左右各约 40 mm 的偏移由双目标定计算，安装参数只填双目中点。车体采用 R3 mini 参考几何。横向偏移、偏航、横滚暂置零，融合节点对输入的轮速线速度乘 1.03023，偏航角速度系数保持 1。保持 `mock: 1` 作为自动控制联锁，详见[参数来源和验证](calibration/GEOMETRY.md)。

在窗边明暗反差较大的场地，左右 ISP 独立自动曝光会导致两路 VIN 时间戳分离。双目采集先预热五次，随后若首次取到的两幅灰度图时间差超过 0.5 ms，让右目跟随左目的曝光及增益，直至本次取流结束。曝光改变对后续图像生效，当前帧仍按原始时间戳做 1 ms 检查。设置失败会停止提供双目数据。单目流程不调整曝光。

传感器 30 Hz，双目启动参数 `stereo_hz` 可选 10 或 15 Hz。若已配对的帧在 VSE 出队时已超过一个传感器周期（约 33.3 ms），同时释放网络裁剪帧及左右灰度帧并重新配对。每次取图最多替换三组，避免无界等待。最后一组仍保留实际采集时间，后续时效检查照常生效。[延迟实测](../10_planning/reports/preview_timing_20261226.md)包含两档对照。

### 现场深度检查

在相机预览所在的 ROS 域，用 `cmake --build build --target stereo_snapshot -j1` 构建[单次抓图程序](tools/stereo_snapshot.cpp)。运行 `./build/stereo_snapshot build/check`，得到 `build/check-left.pgm`、`build/check-right.pgm` 和帧号、采集时间、图像年龄、左右硬件时间。相同前缀会覆盖旧图。程序只订阅双目话题，要求单一发布者，采集时间晚于启动，年龄小于 250 ms，左右相差不超过 1 ms。6 秒内没有合格帧会报错。只在程序成功后查看本次输出。

定位正常时，前方仍可能缺少测距信息。视觉节点每隔约 3 秒记录一次投影计数。全视场有效范围内的点数 `supported` 至少要有 300，中央区域（横向 ±28 cm、高度 −10 至 40 cm）的 `centre` 至少要有 35。检测框内部有效点不足 6 个时计入 `unranged`。只要有无法测距的检测框、上述点数不足或障碍格数超过 1024，规划就不能把这一帧当作有可靠深度的场景。日志为抽样，逐帧结果以 `perception/obstacles.observed` 为准。

### 后轴横向运动检查

低速、无侧滑的阿克曼底盘按近似圆弧前进或倒退时，后轴中心的位移弦线平行于该段中间航向。对已转换到后轴中心的 PnP 增量，计算 `dy·cos(Δyaw/2) − dx·sin(Δyaw/2)`。绝对值超过 8 mm 时本帧跟踪失效，规划预览归零，该帧不作为轮速冲突证据。未更改轮速冲突的锁定和恢复逻辑。

这一暂定阈值适用于当前低速地面场景。上轮 205 帧分段直行的最大横向残差约 5.7 mm。两次静止预检中，车轮反馈为零，视觉却分别出现最大 14.1 和 20.7 mm 的单帧横移。具体成因尚未确定。侧滑、搬动车身或相机松动也可能触发保护。发生此类情况应检查起点和安装。

`stationary_replay` 使用[两次冲突附近的 80 个后轴增量](reports/stationary_20261226.csv)，按每个增量合成三维点及其图像投影，重新测试 PnP 和融合。该文件记录的是增量，非绝对位置。测试同时覆盖合法转弯、正反向移动与持续零轮速的矛盾。

## ROS 2 数据流

以下相对话题使用 `/pathsentry` 命名空间。双目启动文件与旧 `pipeline.launch.xml` 的固定原点节点互斥。

| 话题 | 类型与用途 |
|---|---|
| `camera/stereo` | StereoPair，含左右灰度、右目时间和左目来源 |
| `perception/result` | Perception，保留 H2 检测框、分割 mask 和相同左目来源 |
| `location/visual` | Visual，给出上次后轴坐标系下的位移、偏航、匹配、内点、垂直视差和重投影误差 |
| `perception/obstacles` | Obstacles，车体坐标下的占用点、检测类别和对应三维点，`observed=false` 表示证据不足 |
| `control/velocity` | TwistStamped，`linear.x` 为实际纵向速度，`angular.z` 为偏航角速度。可重映射至域 0 的 `/c10b/velocity` |
| `location/wheel_odom`、`location/visual_odom`、`location/odom` | nav_msgs/Odometry，各自积分的轮速、视觉和融合结果 |
| `location/path`、`/tf` | nav_msgs/Path 轨迹窗口和 odom → base_link 变换 |
| `location/state` | [Location](../09_communacation/msg/Location.msg)，保留来源、采集时间和协方差。tracking、wheel_available、vision_rejected 为诊断量。控制必须同时检查时效、valid 和 is_mock |

视觉里程计先在同一行的 3–100 px 视差范围内用 9×9 零均值归一化互相关搜索，拒绝低纹理和相似的多峰候选。再用双向二维 LK 细化左右目对应点，允许纵向移动以保留真实的垂直残差。相邻帧使用双向金字塔 LK。三角化上一帧特征后，以 PnP RANSAC 和 LM 求解位姿，逆变换并把旋转中心移到后轴。限制图像覆盖、内点比例、重投影误差、物理增量和时间间隔。失败不积分虚假位移。纯视觉断段后可能漏掉真实移动，此时轨迹只用于观察。

轮速按照实际反馈时间梯形积分，采用圆弧模型并插值到相机采集时刻。间隔超过 250 ms 分段，外推最多 100 ms。融合以轮速增量作先验，对同区间的视觉增量做创新检验和卡尔曼更新，再用 SE(2) 雅可比传播位姿协方差。持续零速且视觉创新通过时应用静止约束。速度缺失时保留纯视觉结果，视觉失败时可用轮速短时推算。相机停止则融合停止更新，轮速话题仍可独立观察。协方差模型为工程初值，尚未实车拟合。

控制资格要求无模拟参数、传感器都可用、时间连续且创新通过。定位无有效增量时标记断段，重启前不得用该段恢复实车控制。旧 `location_node` 仍提供固定原点的 mock 接口。

## 历史回放

在挂载了数据集的 Linux ROS 2 构建目录，从仓库根目录执行。X5 部署不上传历史图像。该批采集数据目录与物理左右相反，因此最后一个参数用 `swap`。

```bash
./build/stereo_replay 07_location/calibration/gs130w.yaml \
  07_location/calibration/camera_to_base.yaml 01_data/dataset build/trajectory.csv 0 9104 swap
```

程序按硬件时间排序，略过坏图和超时差的配对。每次丢失都会开始新 segment 并重置该段原点。比较里程时禁止跨段连线。更多数据见[验证记录](../09_communacation/STEREO_REPORT.md)。

[实车闭环纠偏记录](reports/return60_20261226/README.md)对比了低速回线时的双目、轮速及融合轨迹。
