[![PathSentry 实车绕箱与同步建图，左侧实拍，右侧为小车位姿、地图和局部规划，41 秒循环预览](docs/media/x5-drive-20261227-preview.gif)](docs/media/x5-drive-20261227.mp4?raw=true)

**左侧实车，右侧同步建图** · [下载完整 MP4（41 秒，30 fps）](docs/media/x5-drive-20261227.mp4?raw=true) · [轨迹曲线](docs/media/x5-drive-20261227.svg) · [613 帧数据](docs/media/x5-drive-20261227.csv)

# PathSentry Pipeline

PathSentry 是面向低速移动机器人的双目视觉与自主避障项目，覆盖从数据采集到实车验证的完整流程。

- **模型开发**　采集并标注双目图像，用一个模型同时检测行人和车辆、分割可行驶区域，再将模型压缩、量化并部署到地平线 RDK X5。
- **车端运行**　结合双目深度、视觉里程计与轮速更新小车位姿和局部地图，实时规划绕障路线、控制阿克曼底盘，并在网页上同步显示轨迹。

[模块索引](#模块索引) · [数据与模型](#数据与模型) · [端侧感知与整车运行](#端侧感知与整车运行) · [实验结果](#实验结果) · [复现与运行](#复现与运行)

## 项目架构

```mermaid
flowchart TB
    subgraph data["数据与训练"]
        direction LR
        A["01 双目采集"] -->|图像对| B["02 预标注与复核"] -->|检测框与掩码| C["03 多任务训练"]
    end
    subgraph edge["模型优化与部署"]
        direction LR
        D["04 模型压缩"] -->|H2| E["05 量化编译"] -->|BPU 模型| F["06 X5 端侧感知"]
    end
    subgraph car["09 ROS 2 整车通信"]
        direction LR
        G["07 定位建图"] -->|位姿与栅格| J["10 滚动规划"] -->|可行路径| H["08 底盘控制"]
        H -->|任务快照| K["11 网页与回放"]
        H -.->|轮速反馈| G
    end
    data -->|B1 权重| edge
    edge -->|实时双目图像与感知结果| car
    classDef phase1 fill:#dbeafe,stroke:#6094cc,color:#133c70
    classDef phase2 fill:#ccf2ed,stroke:#439988,color:#114940
    classDef phase3 fill:#ffedd5,stroke:#cd8a41,color:#773b0a
    class A,B,C phase1
    class D,E,F phase2
    class G,J,H,K phase3
    style data fill:transparent,stroke:#6094cc
    style edge fill:transparent,stroke:#439988
    style car fill:transparent,stroke:#cd8a41
```

前五个模块在部署前完成数据准备、训练和转换。上车后，感知节点加载编译好的 H2 模型，直接处理相机输入。ROS 2 消息保留图像的来源帧号和采集时间，控制程序 `auto_node` 据此配对位姿和障碍观测，再更新地图、规划路径并跟踪。网页接收同一时刻的数据副本。

## 模块索引

| 模块使用说明 | 输入 → 输出 | 核心方法 |
|---|---|---|
| [01 双目采集](01_data/collect/README.md) | 双路相机 → 图像对、时间索引 | 硬件同步曝光，按时间戳配对，异步存盘 |
| [02 预标注](02_prelabel/README.md) | 图像 → LabelMe 多边形与检测框 | SAM 3.1 分割、Qwen2.5-VL 检测、人工复核 |
| [03 联合训练](03_training/README.md) | 图像、框、掩码 → 权重与评测结果 | YOLO11s 共享主干，联合优化检测和分割 |
| [04 模型压缩](04_pruning/README.md) | B1 权重 → H2 权重与 ONNX | 评估通道剪枝，简化分割头，融合 Conv/BN |
| [05 量化编译](05_quantization/README.md) | H2、校准图 → X5 模型与误差报告 | 导出原始预测头，量化后按 `bayes-e` 编译 |
| [06 端侧感知](06_deploy/README.md) | 实时图像 → 框、掩码与双目灰度图 | VSE 预处理、BPU 推理、CPU 解码与去重 |
| [07 定位建图](07_location/README.md) | 双目、检测框、轮速 → 位姿与地图 | 立体匹配、视觉里程计、轮速融合、栅格更新 |
| [08 底盘控制](08_control/README.md) | 规划、底盘反馈 → 指令与任务结果 | Pure Pursuit 跟踪、指令回读与停稳检查 |
| [09 整车通信](09_communacation/README.md) | 传感器帧与状态 → ROS 2 消息与话题 | 按帧号和时间戳同步，隔离不同运行模式 |
| [10 滚动规划](10_planning/README.md) | 位姿、地图、车速、目标 → 路径与车速 | 搜索前进圆弧，检查车身净空和制动距离 |
| [11 可视化](11_visualization/README.md) | 地图、位姿、路径、状态 → 网页与回放 | SSE 推送快照，Canvas 绘制地图和轨迹 |

## 数据与模型

| 02 · 人工复核后的标注 | 04 · H2 在另一张验证图上的预测 |
|---|---|
| ![标注示例，绿色多边形覆盖可行驶区域，红框为行人，黄框为车辆](02_prelabel/assets/examples/001410.jpg) | ![H2 验证样例，绿色为预测区域，彩色框为检测结果，白框为人工标注](04_pruning/final/visuals/005037.jpg) |

**从图像到训练样本。** 采集器以 1 ms 为默认容差，配对两路 SC132GS 的图像，把硬件时间戳和文件名写入 `index.csv`。预标注阶段按图像编号合并分割多边形和检测框。人工复核后，将 `person`、`vehicle` 导出为归一化检测框，将 `drivable_area` 栅格化为单通道掩码。`manifest.csv` 记录每张训练图对应的检测标签和分割掩码。

**从训练基线到 B1。** 训练、验证、测试分别使用 5,728、716、716 张图像。检测头和分割头共用特征，分割损失结合 BCE 与 Dice。以 E0 为基线，项目对比了高分辨率输入、增加小目标检测层和 Copy-Paste 数据增强。B1 只在训练集使用审核后的目标素材，验证集整体检测指标最高，行人检测仍是短板。[实验设计与各组曲线](03_training/MODEL_OPTIMIZATION.md)

**从 B1 到 X5 模型。** 结构化剪枝减少了计算量，但部分方案损失检测精度。最终选用的 H2 保留三尺度检测头，去掉分割头最高分辨率的细化路径，在 P3 上预测后上采样。量化时再把检测解码移到 CPU，让 BPU 直接输出三组分类、三组框回归和一组分割张量。[候选对比](04_pruning/FINAL_REPORT.md) · [量化与实板对照](05_quantization/CONVERSION_REPORT.md) · [部署模型](06_deploy/models/h2_raw_head.bin)

## 端侧感知与整车运行

**模型和双目各自负责什么？** X5 用左目 960 × 832 图像做推理，输出检测框和 240 × 208 可行驶区掩码。定位模块用两路 640 × 544 灰度图做立体校正和 SGBM 视差估计，结合检测框测距。地图依据三维占用点和有效视线更新。因此，即使纸箱不属于两个检测类别，也能通过双目几何进入地图。分割掩码不能单独授权通行。

**障碍离开画面后如何回线？** 视觉里程计通过光流和 PnP 估计相邻帧运动，再与同一时段的轮速融合。起点为后轴中心，初始车头朝 +x，左侧为 +y。地图随车平移，坐标轴方向保持不变。每格 5 cm，前后各约 2 m、左右各约 1 m。窗口内的障碍需要连续观测到空闲证据才会清除。除起步时车体覆盖的区域外，未知格和窗口外均禁行。规划器根据历史障碍的位置和车身轮廓，判断何时能转回起步直线。

**何时可以向前走？** 3 m 目标按起始方向的位移计算。规划器每帧最多搜索 1.60 m，优先选择能绕开障碍并回到 `y = 0` 的路径。只要可行路径长度达到 **1.5 倍预计制动距离加 250 ms 行驶余量**，且定位、净空和底盘检查通过后即可前进。控制端持续复核反馈，观测失效或路线不足会触发停车。[制动距离计算](10_planning/README.md#制动距离与可行长度) · [到站与中止条件](08_control/README.md#到站与中止)

## 实验结果

| 模块验证记录 | 测试条件 | 结果与观察 |
|---|---|---|
| [01 双目同步](01_data/collect/USAGE.md) | X5 硬件触发，采集 15 对 | 全部落盘，最大左右时间差 86.4 µs |
| [02 标注样例](02_prelabel/README.md#标注效果) | 人工复核后的 3 张叠加图 | 可查看检测框与分割多边形，自动标注准确率待测 |
| [03 联合训练](03_training/MODEL_OPTIMIZATION.md) | 716 张验证图，E0 与 B1 | mAP50–95 提升 0.0046，行人 AP50–95 下降 0.0015 |
| [04 模型压缩](04_pruning/FINAL_REPORT.md) | RTX 4090，单张含后处理 | 融合后 B1 耗时 3.141 ms，H2 耗时 2.680 ms，降幅 14.69% |
| [05 量化对照](05_quantization/CONVERSION_REPORT.md) | 20 张图，X5 与 FP32 对比 | 分割掩码 IoU 99.914%，衡量转换前后一致性 |
| [06 独立感知](06_deploy/reports/stability_20261007.md) | 15 Hz，1,785 个稳态样本 | 双进程取帧至结果返回 P99 为 40.701 ms，不含定位和控制 |
| [07 视觉定位](07_location/reports/straight_20261226.md) | 按卷尺手推前进 1 m | 纯视觉估计前进 1.0157 m |
| [08 实车控制](08_control/reports/segments_20261226.md) | 四段低速直行，分别起停 | 从请求停车到连续零速反馈开始用时 395–493 ms |
| [09 同帧联调](09_communacation/STEREO_REPORT.md) | 均匀光照，静止 120 帧 | 首帧初始化，其余 119 帧深度和 H2 结果配对成功 |
| [10 绕箱仿真](10_planning/reports/auto_driving_x5.txt) | X5 虚拟串口，双箱场景 | 本次停在 x = 2.973 m，重复测试中也出现过中止 |
| [11 实车回放](docs/media/x5-drive-20261227.csv) | 目标 3 m，41 秒共 613 帧 | 最大右偏 0.411 m，末帧估计位置为 (2.741, −0.034) m |

**模型评测。** 融合后的 H2 在[测试集（716 张）](04_pruning/final/test_metrics.json)上的检测 mAP50–95 为 0.2855，分割 IoU 为 0.9932。数据按时间序列划分，验证集与测试集难度不同。上表的量化对照只衡量板端与浮点模型的输出差异。

**实车演示。** 首页两路画面按任务开始时刻对齐。右侧蓝线为后轴已走轨迹，黄虚线为当前可行路径。21.6 秒时小车向右绕得最远，此后逐渐回到起步直线附近。**本次实车任务中止，未通过 3 m 到站验收。** 末帧仍在运动，图中位置来自车载估计。[查看轨迹与制动空间](docs/media/x5-drive-20261227.svg) · [查看地图图例与回放方法](11_visualization/README.md)

## 复现与运行

### 采集、训练与转换

1. **采集和标注**　按[采集指南](01_data/collect/USAGE.md)编译 `ps_collector`，根据[预标注流程](02_prelabel/ps_proj/README.md)配置模型路径。人工复核前检查 [LabelMe 字段兼容性](02_prelabel/README.md#开始使用)。
2. **训练和评测**　准备图像、框和掩码，修改 `dataset.yaml` 中的数据路径。按[训练说明](03_training/README.md)运行 `train.py`、`evaluate.py`，用[实验记录](03_training/artifacts/p01/README.md)核对数据划分与评测结果。
3. **优化和部署**　按[压缩脚本](04_pruning/scripts/README.md)和[量化脚本](05_quantization/scripts/README.md)导出并检查 H2。复用现有模型可直接从 [X5 感知部署](06_deploy/README.md)开始。仓库包含车端 H2 模型。重新训练需另备原始数据集与初始权重，独立编译采集和部署工具需准备 `3rdlibrary/` 依赖。

### 构建与静止检查

本车使用 RDK X5、GS130W(I) 双目、R3 mini 阿克曼底盘与 `c10b.service`。开发环境为 Ubuntu 22.04、ROS 2 Humble 和 C++17。无 X5 SDK 的 Linux Humble 环境可在仓库根目录运行 `make test X5=OFF`，验证通用部分。

按[构建与部署](09_communacation/README.md#构建与部署)上传源码后，在 X5 上执行以下命令。`--map` 只启动网页服务，`--inspect` 接入相机和底盘反馈，不申请使能。用可信局域网内的浏览器打开终端打印的网址。

```bash
cd /opt/auto_driving
make auto
make test
./run_auto_driving --map
./run_auto_driving --target_dis_m 3 --inspect
```

`PASS INSPECT` 表示静止检查时存在可行前段。需要测试故障停车时，按[虚拟底盘回归说明](09_communacation/README.md#自测与实测)准备 `/opt/c10b_control` 并运行 `make test-auto`。

### 实车任务

**下面的命令会使能底盘并驱动车辆。** 仅限已核对[车身与相机标定](07_location/calibration/GEOMETRY.md)的本车、平整封闭场地和静止轻质障碍。先按[现场操作要求](10_planning/AUTO_DRIVING.md#现场操作)检查盲区、独立限位和断电措施，安排人员全程看护。起步前确认物理开关为 ON、车辆静止、底盘未使能，且没有其他控制程序在运行。实际落地制动距离仍待独立测量。

```bash
cd /opt/auto_driving
./run_auto_driving --target_dis_m 3
```

目标距离为 1.0–5.5 m，每次重新建立起点并启动地图服务。按 Ctrl+C 请求停车，异常时现场确认停稳，必要时立即断电。网页只读，关闭页面不会停车。

---

[立项时的项目目标](docs/PROJECT_INTRO.md) · [采集方案](docs/01_data.md) · [标注方案](docs/02_prelabel.md) · [训练方案](docs/03_training.md) · [剪枝方案](docs/04_pruning.md) · [量化方案](docs/05_quantization.md) · [部署方案](docs/06_deployment.md)

以上方案记录早期设计目标。当前实现、产物与测试条件见各模块文档。
