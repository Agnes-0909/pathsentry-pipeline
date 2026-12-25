# Pose of child_frame_id in header.frame_id, at the source stamp.
std_msgs/Header header
string child_frame_id
uint64 source_frame
uint64 hardware_timestamp
geometry_msgs/PoseWithCovariance pose
bool is_mock
bool valid
# Tracking is diagnostic only. Never use it in place of valid and !is_mock.
bool tracking
bool wheel_available
bool vision_rejected
