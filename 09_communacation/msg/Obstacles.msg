# Obstacles in base_link at acquisition. Unknown depth is never free space.
std_msgs/Header header
uint64 source_frame
bool observed
bool is_mock
geometry_msgs/Point32[<=1024] points
int32[] class_ids
geometry_msgs/Point32[] detections
