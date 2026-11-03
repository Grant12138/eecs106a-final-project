# Filtered target position in PX4 local NED. Published by target_estimator.

std_msgs/Header header        # stamp: ROS time of publication

# PX4 clock, microseconds (same timebase as px4_msgs timestamp_sample)
uint64 timestamp_last_update  # exposure time of the last accepted detection

# True once n_consistent detections in a row have passed the gate.
# Goes false again when the filter resets.
bool valid

float32 north                 # m, local NED
float32 east                  # m, local NED
float32 down                  # m, ground level in local NED (D_ground)
float32 std                   # m, 1-sigma horizontal uncertainty (per axis)

uint32 n_accepted             # detections accepted since the last reset
uint32 n_rejected             # detections rejected since the last reset
