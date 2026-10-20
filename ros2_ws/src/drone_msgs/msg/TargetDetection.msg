# One raw detection of the target from a single image.
std_msgs/Header header            # stamp = image stamp, frame_id = camera frame
uint8 TYPE_ARUCO=0
uint8 TYPE_BULLSEYE=1
uint8 type
int32 id                          # ArUco id, or -1
geometry_msgs/Pose pose           # target pose in camera frame
float64[36] covariance            # 6x6 row-major (x y z roll pitch yaw)
float64 pixel_size                # apparent size in px, used for weighting
float64 reprojection_error        # px
