# One bullseye detection in one camera frame. Published by target_detector.

std_msgs/Header header        # stamp: exposure time in ROS time; frame_id: camera frame

# Exposure (mid-exposure) time on the PX4 clock, in microseconds: the same
# timebase as px4_msgs timestamp_sample. The estimator looks up attitude and
# position at this time, so it must be correct.
uint64 timestamp_sample

# Target center in raw (distorted) image pixels at the calibrated resolution.
# The estimator undistorts it with the calibration file.
float32 u
float32 v
float32 pixel_std             # 1-sigma uncertainty of (u, v), px

uint8 METHOD_RED_CENTROID = 0 # detector v1
uint8 METHOD_ELLIPSE_GROUP = 1  # detector v2
uint8 method

float32 radius_px             # radius of the outermost fitted ring, px (0 if unknown)
uint8 n_rings                 # rings in the accepted group (0 for red centroid)
float32 score                 # detector confidence, 0..1
