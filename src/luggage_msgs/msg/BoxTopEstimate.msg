# Read-only single-acquisition geometry. Never authorizes a pickup.
# header carries the acquisition stamp and world frame. frame_seq is YOLO's.
std_msgs/Header header
string yolo_optical_frame
uint32 frame_seq
uint32 generation
string instance_id
bool valid
string reason
# Metres, upward unit normal, long-axis yaw in radians modulo pi.
geometry_msgs/Point center
geometry_msgs/Vector3 normal
float64 width
float64 depth
float64 yaw
bool yaw_valid
float64 confidence
