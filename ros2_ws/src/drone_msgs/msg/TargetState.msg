# Filtered target state in a fixed frame (odom/world).
std_msgs/Header header
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64[36] covariance            # 6x6 on [x y z vx vy vz]
bool detected                     # was a measurement fused at this stamp
float64 time_since_detection      # seconds; grows during occlusion
