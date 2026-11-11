std_msgs/Header header

bool detected

# Target center as the undistorted ray [ray_x, ray_y, 1] in the camera frame.
float64 ray_x
float64 ray_y

int32 num_edges
float64 outer_radius_px
float64 confidence