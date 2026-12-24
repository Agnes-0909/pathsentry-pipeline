# Header stamp is ROS time at acquisition. Hardware ticks are opaque.
CameraFrame source
uint16 INPUT_WIDTH=960
uint16 INPUT_HEIGHT=832
Detection[<=100] detections
uint16 MASK_WIDTH=240
uint16 MASK_HEIGHT=208
# Binary mask in row-major order, background 0, foreground 255.
uint8[49920] mask
float32 infer_ms
float32 post_ms
