# PathSentry Pipeline

> **PathSentry** = Path（可行驶区域）+ Sentry（障碍物哨兵）。
> 在一个仓库中管理数据、训练、量化和 X5 端侧 C/C++ 程序。端侧使用 ROS 2 Humble 连接双目采集、H2 推理、视觉与轮速定位、局部规划及 C10B 反馈。
>
> **命名约定**：仓库 `pathsentry-pipeline` · 代码命名空间 `ps::` · 模型产物前缀 `pathsentry_detseg_vX`

![pipeline](https://img.shields.io/badge/coverage-Data_to_Device-blue) ![target](https://img.shields.io/badge/target-Horizon%20X5-green)

## 在 X5 上运行

板端已部署到 `/opt/cv_pipeline/ros2`。在 X5 的 Bash 中运行以下命令，按 Ctrl+C 退出。

```bash
cd /opt/cv_pipeline/ros2
make stereo-c10b
```

此命令订阅原有 C10B 服务的轮速，启动双目、H2、定位和规划预览。没有电控时用 `make stereo` 观察纯视觉结果。双目内外参来自本机 EEPROM。安装参数按前移 200 mm、镜头离地 100 mm 和水平安装设置，车体使用 R3 mini 标称几何。轮速线速度按[最后两段 1 m 手推](07_location/reports/wheel_20261226.md)暂取 1.03023 倍。侧移、偏航、横滚和角速度比例尚待标定，保留预览联锁。详见[参数来源与示意图](07_location/calibration/GEOMETRY.md)。预览只发布到 `/pathsentry/planning/preview`，不启动串口控制节点。保留 `make run` 用于单目和定位 mock 回归。

Mac 端执行 `make deploy` 更新源码。在 X5 运行 `make check-feedback` 构建并验证。各模式独占相机，切换前先退出原进程。详见[双目验证记录](09_communacation/STEREO_REPORT.md)、[规划时延与纠偏回放](10_planning/reports/preview_timing_20261226.md)和[仿真轨迹](11_visualization/bypass.svg)。

详见 [ROS 2 构建、话题与测试](09_communacation/README.md)、[定位协议](07_location/README.md) 和 [C10B 控制边界](08_control/README.md)。

## 全链路总览（本仓库覆盖范围）

| # | 阶段 | 目录/文档 | 产出 |
|---|---|---|---|
| 1 | 数据收集与任务定义 | [docs/01_data.md](docs/01_data.md) → `data/`, `tools/` | 开源数据 + 本地采集数据集、金标准测试集 |
| 2 | VLM 预标注（双分支） | [docs/02_prelabel.md](docs/02_prelabel.md) → `prelabel/` | 大模型分支 / 微调小模型分支的自动化标注 |
| 3 | 模型选型与训练 | [docs/03_training.md](docs/03_training.md) → `training/` | 检测+分割双头基线模型（FP32） |
| 4 | 剪枝与结构优化 | [04_pruning/README.md](04_pruning/README.md)（方案背景：[docs/04_pruning.md](docs/04_pruning.md)）→ `04_pruning/` | H2 双输出 PyTorch/ONNX 候选、剪枝与测速证据 |
| 5 | 量化 | [05_quantization/README.md](05_quantization/README.md)（方案背景：[docs/05_quantization.md](docs/05_quantization.md)）→ `05_quantization/` | RDK X5 PTQ、BPU `.bin` 和 B1/H2 耗时对比 |
| 6 | 感知 | [06_deploy](06_deploy/README.md) | 15 Hz 左目 VSE → BPU、检测框和二值 mask |
| 7 | 定位 | [07_location](07_location/README.md) | 双目校正、视觉里程计、轮速积分与融合定位 |
| 8 | 控制 | [08_control](08_control/README.md) | C10B 串口驱动、速度请求、反馈、使能与停车 |
| 9 | ROS 2 通信 | [09_communacation](09_communacation/README.md) | 消息定义、话题、XML 启动和端侧集成测试 |
| 10 | 规划 | [10_planning](10_planning/README.md) | 局部避障和回到起始直线的速度预览 |
| 11 | 可视化 | [11_visualization](11_visualization/README.md) | 轨迹、TF、RViz 和仿真结果 |

```
data ──► prelabel ──► training ──► pruning ──► quantization ──► deploy (X5)
 ▲           │            │                                  │
 └─── 困难样本回传闭环（data flywheel）◄─── 端侧高不确定性帧 ◄──┘
```

仓库目录结构：

```
pathsentry-pipeline/
├── README.md            # 总体方案：架构、里程碑、风险
├── docs/                # 七篇方案文档（项目介绍 + 六阶段详案）
├── 01_data/             # 阶段1 数据收集
│   └── collect/         #   ps_collector 双目采集工具（core/capture/storage/cli/app 模块化）
├── 02_prelabel/         # 阶段2 VLM 预标注（规划）
├── 03_training/         # 阶段3 模型训练（规划）
├── 04_pruning/          # 阶段4 剪枝与结构优化（已完成 P02 实验）
├── 05_quantization/     # 阶段5 量化与 RDK X5 转换（进行中）
├── 3rdlibrary/          # 各阶段共享的第三方 SDK 与运行库
├── 06_deploy/           # 阶段6 左目采集和推理，含 ROS 2 入口和原性能测试工具
├── 07_location/         # 双目、轮速里程计和融合
├── 08_control/          # C10B C++ 驱动及 ROS 2 控制节点
├── 09_communacation/    # ROS 2 消息、启动文件和跨进程测试
├── 10_planning/         # 局部规划和跟踪预览
├── 11_visualization/    # 轨迹和仿真可视化
├── CMakeLists.txt       # 整车路径统一使用 pathsentry 包
├── package.xml
├── Makefile             # 部署、构建、测试和运行入口
└── reports/             # 各阶段验收报告（规划）
```

---

## 1. 任务定义

| 项目 | 内容 |
|---|---|
| 硬件 | 双目立体相机（左右目同步 RGB）+ 视觉小车 |
| 任务 A：障碍物检测 | 左目图像 → 障碍物 bbox + 类别（约 12 类长尾类别：行人、锥桶、椅腿、电线、宠物、台阶边缘、花盆、栏杆、车辆、玩具、坑洞、其他障碍物） |
| 任务 B：可行驶区域分割 | 左目图像 → 逐像素二分类（可行驶 / 不可行驶），可扩展为多类（路面 / 草地 / 边界 / 未知） |
| 端侧推理 | 仅左目 RGB 进模型；双目深度（SGBM / X5 SAE）在推理之外与 2D 检测融合得到障碍物 3D 距离 |
| 目标性能（X5 BPU） | 检测 + 分割总延迟 < 50ms（20 FPS 以上）；INT8 量化后 mAP 掉点 < 2%，mIoU 掉点 < 3%；5m 内测距误差 < 10cm |

## 2. 总体架构

```
┌────────────────────────────────────────────────────────────────────┐
│ (1) 数据层                                                          │
│   开源数据集(RUGD/RELLIS-3D/KITTI…) + 小车实地采集(双目+IMU同步)      │
└──────────────┬─────────────────────────────────────────────────────┘
               ▼
┌────────────────────────────────────────────────────────────────────┐
│ (2) 预标注层（两个独立分支，二选一即可）                              │
│   分支A：大 VLM 开放词汇预标注（Qwen2.5-VL-72B / GLM-4.5V）          │
│   分支B：微调小 VLM（Qwen2.5-VL-3B + LoRA）做低成本大规模预标注       │
│   ↓ 人工抽检 + 修正（10%~20% 抽样）→ 产出训练级标注                   │
└──────────────┬─────────────────────────────────────────────────────┘
               ▼
┌────────────────────────────────────────────────────────────────────┐
│ (3) 训练层                                                          │
│   检测：YOLOv11-s / RT-DETR；分割：YOLOv11-seg / PP-LiteSeg          │
│   开源数据预训练 → 本地域数据微调（两阶段 / 混合训练）                 │
└──────────────┬─────────────────────────────────────────────────────┘
               ▼
┌────────────────────────────────────────────────────────────────────┐
│ (4) 剪枝：Torch-Pruning 结构化通道剪枝 30%~50% + 微调恢复             │
└──────────────┬─────────────────────────────────────────────────────┘
               ▼
┌────────────────────────────────────────────────────────────────────┐
│ (5) 量化：PTQ 校准（进阶 QAT），INT8 精度验证                         │
└──────────────┬─────────────────────────────────────────────────────┘
               ▼
┌────────────────────────────────────────────────────────────────────┐
│ (6–11) X5 双目采集 → H2 与里程计 → 规划预览与轨迹显示            │
│    通过 ROS 2 订阅传递，双目深度、融合与规划留待后续实现               │
└────────────────────────────────────────────────────────────────────┘
```

## 3. 文档索引

| 文档 | 内容 |
|---|---|
| [docs/PROJECT_INTRO.md](docs/PROJECT_INTRO.md) | **项目介绍**：问题背景、技术链路、亮点、目标性能 |
| [docs/01_data.md](docs/01_data.md) | 数据收集与任务定义：开源数据集选型、采集规范、类别体系、数据管理 |
| [docs/02_prelabel.md](docs/02_prelabel.md) | 预标注：大模型分支与小模型微调分支的设计、prompt 工程、质量评估 |
| [docs/03_training.md](docs/03_training.md) | 模型选型与训练：开源+本地数据融合策略、训练配方、评价指标 |
| [docs/04_pruning.md](docs/04_pruning.md) | 剪枝：结构化剪枝方法、稀疏率搜索、恢复训练、误差控制 |
| [docs/05_quantization.md](docs/05_quantization.md) | 量化：PTQ/QAT、校准集构建、精度验证 |
| [06_deploy/README.md](06_deploy/README.md) | RDK-X5 左目 VIO/VSE、socket FD 传递、BPU raw-head 推理和 DFL 后处理 |

## 4. 分阶段里程碑

| 阶段 | 周期 | 交付物 | 通过标准 |
|---|---|---|---|
| M1 数据 | 2~3 周 | 开源数据就绪 + ≥5k 帧本地采集 + 类别体系 v1 | 采集覆盖 ≥6 类场景；标注抽检一致率 ≥90% |
| M2 预标注 | 2 周 | 两个分支各产出 ≥3k 帧预标注 | 与人工标注对比：检测 IoU≥0.5 命中率 ≥85%，分割 mIoU ≥70 |
| M3 训练 | 2 周 | 检测 + 分割基线模型 | 本地测试集 mAP@0.5 ≥0.60，mIoU ≥0.75 |
| M4 剪枝 | 1 周 | 剪枝模型 | mAP 掉点 ≤2%，mIoU 掉点 ≤3%，FLOPs 降 ≥35% |
| M5 量化 | 1 周 | INT8 模型 | 相对剪枝模型 mAP 掉点 ≤1% |
| M6 部署 | 2 周 | X5 上 C++ 推理 + 3D 融合 demo | 端到端 ≥20 FPS，实测测距 5m 内误差 <10cm |

## 5. 关键风险与对策

| 风险 | 对策 |
|---|---|
| VLM 分割输出 mask 边界粗糙 | mask 作为预标注仅做初始化，必须人工/几何后处理精修；或改用 SAM 以 VLM 文本提示生成 mask |
| 剪枝+量化叠加掉点超预期 | 每步独立验证；预留 QAT 联合恢复训练预算 |
| 双目深度在弱纹理草地漂移 | 评测单独覆盖草地场景；必要时融合 IMU/时序滤波 |
| 长尾类（电线/坑洞）样本极少 | 定向补采 + copy-paste 数据增广 + 困难样本回传闭环 |
