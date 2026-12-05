# Filtered target position on the ground, in PX4's local NED frame (the frame of
# VehicleLocalPosition and TrajectorySetpoint).
std_msgs/Header header

# True once enough consistent detections have been accepted.
bool valid

# Target position in meters.
float64 north
float64 east
# Down coordinate of the ground plane the target was placed on (D_ground). Measured from
# the center dot once it has been seen up close, from the takeoff pad before that.
float64 down

# Down coordinate of PX4's reference point once landed on the target, measured from the
# center dot. NaN until the dot has been seen up close.
float64 landed_down

# 1-sigma uncertainty of north and east, in meters.
float64 std_dev

# Pickup box: the direction its long side points, as a heading (rad, from north toward east).
# The box looks the same turned half a turn, so it's within -pi/2 to pi/2. NaN until the box
# has been seen a few times.
float64 box_yaw

# Detections accepted since the filter last (re)started.
uint32 num_detections

# Capture time of the latest accepted detection. The mission uses it to tell
# when the target has been lost.
builtin_interfaces/Time last_detection
