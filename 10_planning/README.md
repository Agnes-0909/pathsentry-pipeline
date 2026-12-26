# 直线跟踪与避障预览

固定参考是启动时 `odom` 的 y=0，绕障期间保留这条线。[planner_node](src/planner_node.cpp) 只匹配帧号和采集时间同时一致的 `location/state` 和 `perception/obstacles`。车体点变换到局部平面后，用车辆外形加 0.12 m 余量检查候选轨迹。

1. [深度计算](../07_location/src/depth.cpp) 对视觉里程计处理的每一对图像并行运行 SGBM。在 320×272 校正图上先用左图寻找右图匹配，再按 9×9 窗口的局部对比度、零均值归一化互相关和右图回查左图的 7×7 Census 描述子检验匹配。低纹理、相关性不足或存在等价候选的点标为无效，不计入前方可观测点数。用全分辨率视差和安装参数把有效点投到车体。将离地 0.045–0.50 m、前方 2.5 m 内的点按 7.5 cm 网格聚合。地面参考来自镜头离地 100 mm、平视 0° 的安装设置。
2. 检测框通过逆校正映射、旋转和 VSE 裁剪关联到同帧深度。框内采样取前向距离中值。几何占用点负责规划，类别和框内三维点用于诊断。检测框缺乏深度、前方支撑不足时按未知处理。当前没有使用分割掩码来界定道路边界。
3. [规划器](include/ps/planning.hpp) 优先复用仍可行的轨迹，否则尝试直接回线，再搜索左右偏移。用五次曲线生成驶出、绕过和回归段。每隔约 2.5 cm 检查转弯半径和有朝向的车体矩形。当前后轴至前后边界分别为 239 和 34 mm，车宽 190 mm。依据 144 mm 轴距、162 mm 轮距和右前轮转角限值，两个方向统一采用约 354 mm 的半径下限，见[几何说明](../07_location/calibration/GEOMETRY.md)。没有可行候选时保持停止。
4. [跟踪器](../08_control/include/ps/tracker.hpp) 前视 0.28 m，按目标点在后轴坐标系中的位置计算曲率。输出线速度上限 0.08 m/s，偏航角速度上限 0.30 rad/s。没有倒车、动态障碍预测或全局路径搜索。

| 话题 | 含义 |
|---|---|
| `/pathsentry/planning/path` | nav_msgs/Path，当前候选轨迹，停止时清空 |
| `/pathsentry/planning/status` | std_msgs/String，mock_preview、blocked、localization_unavailable、tracking_lost、depth_unknown、invalid_obstacle、stale 或 timeout |
| `/pathsentry/planning/preview` | geometry_msgs/TwistStamped，车体速度预览。无效时归零。活动预览每 40 ms 检查一次，输出间隔或上一帧采集至今的时间超过 350 ms 都会归零 |

## 单次绕箱回线

[左右转实测与 4 米预览](../07_location/reports/left_after_update_20261226/README.md)采用两次完整短弧拟合的曲率。双目 launch 可选 `line_trial:=true goal_x:=3.5 arc_preview:=true`，只在 `mock: 1` 下允许启动，使用 `planning/preview` 检查转向建议。接近终点时，前视距离从 28 cm 缩到 20 cm，按左右方向分别补偿，偏航角速度限制在 ±0.15 rad/s。此选项默认关闭，禁用于非模拟车体标定。短弧标定继续使用 `goal_x=1.0` 且关闭这项补偿。

[4 m 场地记录与对照图](reports/course4_20261226.md)区分了静止实车预览和虚拟底盘运动。默认关闭 `line_trial`。开启后，[单次规划](include/ps/line_trial.hpp)以起步后轴为原点。`stereo.launch.xml` 的 `goal_x` 默认 3.5 m，直接运行节点时默认 5.5 m。双目 launch 不启动控制驱动。

针对单个静止纸箱，首次观测正面后保留 32 cm 纵深，横向至少覆盖中线两侧各 15 cm。实际边界可能超过估计。车身余量在常规 12 cm 上增加 5 cm。常规回线空间不足时搜索更早回线的平滑轨迹，仍检查转弯半径、车身与终点车头净空。按虚拟底盘响应预留 3 cm 请求停车，横向和航向满足要求时发布 `goal_reached`，到站后不再重新起步。

在 X5 工程目录运行 `make test-course` 可复现一次 ROS 2 闭环，输出目录含 `run.log`、`trajectory.csv` 与 `paths.csv`。程序仅使用私有 PTY、独立进程标定和 localhost 域 86，无实车端口参数。运动时输入为仿真视差、视觉增量和串口反馈。实机标定保持 `mock: 1`，只发预览。

## 预览延迟和纠偏回放

视觉节点并行执行双目深度与视觉里程计，当前帧角点提取和前后帧跟踪也可并行。深度匹配仍使用整幅图。在线路径只在投影会读取的格点执行匹配校验，沿极线回查时仍搜索全部候选，未检查的格点统一无效。离线 `Depth::compute` 默认保留稠密结果。

在 X5 工程根目录构建只读工具 `cmake --build build --target preview_timing -j1`。启动双目预览后，在已加载同一 ROS 环境及域的终端运行 `./build/preview_timing 60`。收到首条规划状态后预热 3 秒，再统计 60 秒。工具只订阅 ROS 消息，不打开串口。可追加一个 CSV 路径导出连续有效预览的采集与到达时间。若收到停止状态或相邻有效预览之间上一帧已过期，导出失败。

重点对比 `moving_preview`（本帧采集至非零预览到达）、`output_gap`（相邻非零预览的接收间隔）和 `previous_age`（下一条非零预览到达时上一帧的年龄）。若场景中发生受阻等正常停车，前后两条非零预览可能跨越停车时段，需结合 `planning/status` 判断原因。

[X5 延迟对照与模拟纠偏结果](reports/preview_timing_20261226.md)包含所用时序。`make test` 中的 `preview_replay` 在模拟中按实测时间先采集位姿、再应用对应的预览，检查直行、两侧纠偏及绕障回线。

**运行边界**　所有结果仅供预览。未知栅格、视野外、悬空或低矮物体、纹理缺失、反光和动态目标都可能导致遗漏。当前可行性仅针对已观测的离散障碍点。启动文件没有控制命令桥或使能步骤，不能据此在实车上自主行驶。实车试验前仍需核对安装对中、偏航和横滚、改装外廓、轮速比例和方向、转向能力、制动距离、绕行净空及独立急停。

[查看仿真轨迹和 RViz 配置](../11_visualization/README.md)

## 短程直行对照

[30 cm 路径检查与纠偏回放](reports/straight_window_20261226.md)用同一批 X5 障碍点对比近处路径和默认 4 m 规划，并用实测时序比较 30 cm、1 m、1.5 m 处的纠偏误差。两项均为离线测试，不改变实时规划、使能条件或控制输出。
