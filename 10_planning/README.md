# 直线跟踪与避障预览

固定参考是启动时 `odom` 的 y=0，绕障期间保留这条线。[planner_node](src/planner_node.cpp) 只匹配帧号和采集时间同时一致的 `location/state` 和 `perception/obstacles`。车体点变换到局部平面后，用车辆外形加 0.12 m 余量检查候选轨迹。

1. [深度计算](../07_location/src/depth.cpp) 在隔帧的 320×272 校正图上运行 SGBM，恢复全分辨率视差，用安装参数投到车体。将离地 0.045–0.50 m、前方 2.5 m 内的点按 7.5 cm 网格聚合。地面高度来自模拟外参。
2. 检测框通过逆校正映射、旋转和 VSE 裁剪关联到同帧深度。框内采样取前向距离中值。几何占用点负责规划，类别和框内三维点用于诊断。检测框缺乏深度、前方支撑不足时按未知处理。当前没有使用分割掩码来界定道路边界。
3. [规划器](include/ps/planning.hpp) 优先复用仍可行的轨迹，否则尝试直接回线，再搜索左右偏移。用五次曲线生成驶出、绕过和回归段。每隔约 2.5 cm 检查转弯半径和有朝向的车体矩形。没有可行候选时保持停止。
4. [跟踪器](../08_control/include/ps/tracker.hpp) 前视 0.28 m，按目标点在后轴坐标系中的位置计算曲率。输出线速度上限 0.08 m/s，偏航角速度上限 0.30 rad/s。没有倒车、动态障碍预测或全局路径搜索。

| 话题 | 含义 |
|---|---|
| `/pathsentry/planning/path` | nav_msgs/Path，当前候选轨迹，停止时清空 |
| `/pathsentry/planning/status` | std_msgs/String，mock_preview、blocked、localization_unavailable、tracking_lost、depth_unknown、invalid_obstacle、stale 或 timeout |
| `/pathsentry/planning/preview` | geometry_msgs/TwistStamped，车体速度预览。无效时发零，活动预览超过 350 ms 未更新也会归零 |

**运行边界**　所有结果仅供预览。未知栅格、视野外、悬空或低矮物体、纹理缺失、反光和动态目标都可能导致遗漏。当前可行性仅针对已观测的离散障碍点。启动文件没有控制命令桥或使能步骤，不能据此在实车上自主行驶。恢复实车试验前仍需核实外参、几何、轮速比例和方向、制动距离、绕行净空及独立急停。

[查看仿真轨迹和 RViz 配置](../11_visualization/README.md)
