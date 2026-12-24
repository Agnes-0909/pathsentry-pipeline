# 07 定位接口

`location_node` 是用 C++17 编写的 ROS 2 节点，节点名为 `location_mock`。它只在收到推理结果时发布一条定位消息。感知停止后没有新位姿，控制节点会将最后一条标为过期。

| 方向 | 话题 | 消息 |
|---|---|---|
| 输入 | `/pathsentry/perception/result` | [pathsentry/msg/Perception](../09_communacation/msg/Perception.msg) |
| 输出 | `/pathsentry/location/state` | [pathsentry/msg/Location](../09_communacation/msg/Location.msg) |

输入包含整帧检测框、二值分割图、推理和后处理耗时。当前 mock 只使用来源元数据。它保留采集时刻、帧号及硬件时间戳，不用回调执行时刻覆盖采集时刻。无检测框的结果也是一帧有效输入。

| 输出字段 | 约定 |
|---|---|
| `header.stamp` | 原样复制 `source.header.stamp`，即 X5 取到 VSE 帧时的 ROS 时间 |
| `source_frame`, `hardware_timestamp` | 对应 `source.frame_number`, `source.hardware_timestamp`。硬件时钟保持原值，不能和 ROS 系统时间直接相减 |
| `header.frame_id`, `child_frame_id` | `odom`, `base_link`，表示车体在局部里程计坐标系中的位姿 |
| `pose.pose` | 位置单位 m，车体 x 向前、y 向左、z 向上，姿态用单位四元数 xyzw。mock 固定为原点及 (0, 0, 0, 1) |
| `pose.covariance` | 6×6 行优先，顺序为 x、y、z、绕 x、y、z 旋转。mock 未估计协方差，全零不得解释为无噪声 |
| `is_mock`, `valid` | 当前恒为 true、false。控制节点单独检查两个字段 |

接入真实定位时替换 [location_node.cpp](src/location_node.cpp) 内的估计过程，保留话题、坐标系和时间语义。估计失败时置 `valid=false`，避免重新打时间戳复用旧位姿。若需要轮速反馈，可增加对 `/pathsentry/control/velocity` 的订阅。上游没有给出相机内外参和深度数据，当前实现不从二维框估计距离。
