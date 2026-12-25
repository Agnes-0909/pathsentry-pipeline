CameraFrame source
uint32 skew_ns
bool tracking
uint32 inliers
uint32 matches
float32 median_vertical_px
float32 reprojection_px
# Increment in the previous rear-axle frame. Never integrate across a reset.
uint64 previous_frame
geometry_msgs/Pose delta
