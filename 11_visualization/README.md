# 轨迹查看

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
