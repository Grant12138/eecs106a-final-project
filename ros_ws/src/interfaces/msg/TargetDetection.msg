std_msgs/Header header

bool detected

# Target center as the undistorted ray [ray_x, ray_y, 1] in the camera frame.
float64 ray_x
float64 ray_y

int32 num_edges
float64 outer_radius_px
# Radius of the center dot divided by the focal length (both in pixels), so the dot's
# distance is its real radius / dot_radius. 0 if the dot couldn't be told apart from the rings.
# For the pickup box: sqrt(length x width) / 2 of its top, over the focal length.
float64 dot_radius
float64 confidence

# Height of the detected point above the ground the target stands on (m): 0 for the
# bullseye and the GCP's center, the box's height when it's the middle of the box's top.
float64 height_above_ground

# Which way the pickup box points: the ray to the point half its length along its long side
# from the middle of its top, on its top like ray_x, ray_y. Only when has_axis is true.
bool has_axis
float64 axis_ray_x
float64 axis_ray_y
