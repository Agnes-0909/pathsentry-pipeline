# 11 · 实时建图、轨迹与回放

本模块让观察者在同一页面看到小车已经走过的轨迹、当前地图以及下一段可执行路线。网页显示控制端送来的采样结果，不接入电机、相机或使能服务。关闭页面不会让车辆停车。

[![实车绕箱与同一时刻的地图、轨迹和局部规划](../docs/media/x5-drive-20261227-preview.gif)](../docs/media/x5-drive-20261227.mp4?raw=true)

[下载完整 MP4 · 41 秒](../docs/media/x5-drive-20261227.mp4?raw=true) · [逐帧数据](../docs/media/x5-drive-20261227.csv) · [轨迹与可行长度曲线](../docs/media/x5-drive-20261227.svg)

## X5 实时建图

在 X5 上执行下面两条程序命令可以先打开网页，再做静止采样。两条命令都不申请使能。

```bash
cd /opt/auto_driving
./run_auto_driving --map
# 在同一子网的电脑或手机上打开终端打印的网址
./run_auto_driving --target_dis_m 3 --inspect
```

本车地址示例为 [http://192.168.1.12:8088/](http://192.168.1.12:8088/)，以终端打印为准。正常行驶命令也会自动启动服务，无需再次打开网页。去掉 `--inspect` 会驱动车辆，操作前请阅读[现场要求](../10_planning/AUTO_DRIVING.md#现场操作)。

| 页面区域 | 看什么 |
|---|---|
| 跟随小车 | 4 m × 2 m 滚动窗口，5 cm 一格。坐标轴保持起步方向，+x 向前、+y 向左。车内圆点是后轴中心，箭头是当前车头方向 |
| 任务全景 | 同时查看起点、目标、全程轨迹和当前窗口。斜纹区域在窗口外，已经移出的地图格不再保留 |
| 格值与轨迹 | 红色为原始障碍，青绿色为空闲，深蓝灰为未知。蓝色实线为已走轨迹，黄虚线为当前规划。鼠标移入可查看坐标和格值 |
| 任务与位姿 | 进度按 `x / 目标距离` 计算。车速来自校正后的底盘反馈，航向从弧度换算成度。可行路径只显示当帧允许执行的前段 |
| 已观测区域 | `(空闲格数 + 障碍格数) / 3200`，随窗口移动而变化，与任务完成比例无关 |
| 回放 | 任务结束后可播放或拖动进度条，点击“回到末帧”查看最后状态。新任务自动重置，网页断线后会重连 |

## 输入、输出与技术路线

```text
auto_node 的同帧地图、后轴位姿、规划及底盘反馈
    → MapFeed 非阻塞本机数据报
    → map_server.py 校验、缓存、推送最新采样
    → 浏览器 EventSource 接收事件，Canvas 绘制地图与车体
```

1. [发送端](live/map_feed.cpp)使用有限长度的 JSON 数据报。没有查看器或队列已满时可以丢弃可视化采样，控制线程不等待浏览器。虚拟底盘与实车使用不同的本机套接字。
2. [服务端](live/map_server.py)按 `run` 区分任务，检查地图尺寸和时间顺序。轨迹点相距至少 1 cm 时加入折线，历史记录仍保存接收到的逐帧姿态。新任务清空上一段缓存。
3. [网页](live/index.html)按地图原点和分辨率换算世界坐标。每个格子的中心为 `(x0 + (i + 0.5)r, y0 + (j + 0.5)r)`，绘制时将屏幕纵轴反转，让 +y 向上。回放按采集时间差推进，切换视角不会重新计算规划。

| 输入字段 | 含义与单位 |
|---|---|
| `run`、`mode`、`phase`、`goal` | 任务编号、实车/检查/仿真模式、当前阶段和目标 x（m） |
| `t`、`start`、`number` | 当前采集时刻与首帧时间（ms）、本次任务的采样序号。采样序号独立于相机帧号 |
| `x, y, yaw, v`、`body` | 后轴位置（m）、航向（rad）、车速（m/s）、相对于后轴的前界、后界和车宽（m） |
| `grid`、`cells` | 左下角坐标、分辨率、宽和高。格子从左下起按行排列，x 先递增。`?` 未知、`.` 空闲、`#` 障碍 |
| `path`、`covered`、`required` | 规划采样点、可执行弧长与最低制动空间需求，单位 m。无可执行路径时线路为空 |
| `trail`、`age` | 实时快照附带的轨迹和距服务端上次接收数据的时长（ms） |

网页显示的是原始栅格。车身范围、障碍余量和转向限制仍由[规划器](../10_planning/README.md)检查，不能用屏幕上两条线的距离代替车辆净空。

### 只读 HTTP 接口

| 请求 | 输出 |
|---|---|
| `GET /` | 监看与回放页面 |
| `GET /events` | SSE 事件流，连接时先发当前快照，随后更新实时采样与终态 |
| `GET /history` | 最近一次任务的 JSON 采样数组，至多 1,800 帧 |
| `GET /health` | `pathsentry-map-v1`，表示网页服务可达 |

服务优先绑定 X5 的 wlan0 局域网地址，端口 8088。只允许同子网访问，无账号认证，应在可信网络使用。没有新数据和在线页面约 30 分钟后服务会退出。记录只驻留在内存中，服务重启或下一次任务开始后无法从该接口取回旧记录。

需要复查时，在同一子网的电脑上于下一次任务前保存历史。`/history` 只含观测帧，`arrived`、`checked`、`aborted` 等结束事件单独从 `/events` 读取。另请保留 X5 终端日志，网页不记录所有故障原因或停稳回执。

```bash
base=http://192.168.1.12:8088
curl -fsS "$base/history" -o history.json
curl -fsSN "$base/events" | head -n 1 > last-event.txt
```

`last-event.txt` 的首行包含 SSE 的 `data: ` 前缀。解析 JSON 前先去掉此前缀，再核对快照和历史记录的 `run` 是否一致。

## 示例视频与数据说明

[完整 MP4](../docs/media/x5-drive-20261227.mp4?raw=true) 将左侧实拍和右侧网页回放从任务起点对齐，取共同的前 41 秒离线合成。原片为 3216 × 1080、30 fps，页首动图以 5 fps 循环播放。网页采样约 15 Hz，视频帧率与传感器采样频率不同。网页服务不会自动录制实拍或生成 MP4。

[配套 CSV](../docs/media/x5-drive-20261227.csv)从同一任务的 613 帧历史提取。`elapsed_ms` 为首帧起算的毫秒数，`yaw_rad` 为弧度，其他数值列用后缀标明单位。`phase` 保留采样时的阶段，最后一条数据位于 41.000 s，后续结束事件为 `aborted`。末帧 x = 2.741 m、y = −0.034 m，仍有速度反馈，不能将其当作停车位置。CSV 用于复核曲线，不含完整栅格和路径点。

## 自测与实测

在仓库根目录运行[离线测试](live/test_map_server.py)，只需要 Python 3 标准库。测试使用临时本机端口，不连接车辆。

```bash
python3 -B 11_visualization/live/test_map_server.py -v
```

| 验证 | 结果 |
|---|---|
| 离线单元与 HTTP 测试 | 4 项通过，覆盖错序与结束后迟到帧、新任务重置、坏栅格拒绝、只读接口与事件推送 |
| [实车静止采样](live_inspect.png) | 共 17 帧。末帧空闲 616 格、障碍 39 格、可行路径 1.60 m，与控制端一致 |
| [虚拟底盘 3 m 绕障](live_pty.png) | 一次完成任务的记录含 719 帧，末帧 x = 2.974 m、y = 0.037 m。重复试验中，开启与关闭监看均出现过右绕时制动空间不足而中止，另有一次虚拟串口测试提前中断 |
| [实车任务](../docs/media/x5-drive-20261227.csv) | 613 帧包含 15 帧建图和 598 帧行驶采样。实车终态与上面的虚拟底盘结果分开记录 |

在 X5 上运行 `python3 -I 11_visualization/live/map_server.py --simulation` 可接收[虚拟底盘](../08_control/tests/bench_pty.cpp)的 `--auto-course` 数据，测试服务仅监听 X5 本机 `127.0.0.1:18088`。Ctrl+C 结束测试服务。

## 离线轨迹和 RViz

![相机安装和底盘尺寸](mount.svg)

绿色尺寸来自实车测量。其余车体尺寸来自固件和 CAD，详见[参数说明](../07_location/calibration/GEOMETRY.md)。

![模拟绕障轨迹](bypass.svg)

上图由 [navigation.cpp](../09_communacation/tests/navigation.cpp) 调用 [plot.hpp](plot.hpp) 绘制，使用 R3 mini 标称几何和理想运动学。每次 `make test` 在 `build/` 下生成 `straight.csv`、`offset.csv`、`bypass.csv` 以及 `bypass.svg`。表中 x、y 为米，yaw 为弧度，v 和 w 为追踪器输出。

有图形环境及 RViz2 时，可在与 `make stereo-c10b` 同一台主机的另一个终端运行。使用 `make stereo` 时将域号改为 73。

```bash
cd /opt/cv_pipeline/ros2
source /opt/ros/humble/setup.bash
source install/share/pathsentry/local_setup.bash
ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 rviz2 -d 11_visualization/trajectory.rviz
```

固定坐标系是 odom，网格 0.25 m。青色为融合轨迹，橙色为规划预览，TF 显示后轴中心。停车、丢失跟踪或观测不足时预览线为空。无图形环境可读取 `/pathsentry/location/state` 和 `/pathsentry/planning/status`。

此 RViz 配置使用常规预览话题。观察自动任务时，按[实际命名空间](../09_communacation/README.md#自动任务的输入输出)选择 `/pathsentry/auto/location/path`、`/pathsentry/auto/planning/path`、`/pathsentry/auto/location/local_map` 及 `/pathsentry/auto/tf`。
