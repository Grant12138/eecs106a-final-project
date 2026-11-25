std_msgs/Header header

bool detected

# Target center as the undistorted ray [ray_x, ray_y, 1] in the camera frame.
float64 ray_x
float64 ray_y

int32 num_edges
float64 outer_radius_px
# Radius of the center dot divided by the focal length (both in pixels), so the dot's
# distance is its real radius / dot_radius. 0 if the dot couldn't be told apart from the rings.
float64 dot_radius
float64 confidence