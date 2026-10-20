std_msgs/Header header
string state                      # IDLE SEARCH APPROACH ALIGN DELIVER RETREAT LAND ABORT
float64 horizontal_error          # m, drone-to-predicted-drop-point
float64 position_std              # m, sqrt of max eigenvalue of xy covariance
bool release_commanded
