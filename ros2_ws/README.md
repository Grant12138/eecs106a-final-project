# ros2_ws

ROS 2 workspace (tested target: Humble on Ubuntu 22.04; Jazzy should also work).

```bash
# deps
sudo apt install ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-image-transport python3-opencv python3-numpy
pip install djitellopy pyserial          # real drone / serial release only

# build
cd ros2_ws && colcon build --symlink-install && source install/setup.bash

# run everything against the mock drone (no hardware)
ros2 launch drone_bringup mock.launch.py
ros2 topic echo /delivery/status          # watch SEARCH -> APPROACH -> ALIGN -> DELIVER
ros2 run rqt_image_view rqt_image_view /target/debug_image

# real Tello
ros2 launch drone_bringup tello.launch.py
```

Unit tests for the pure-Python modules run without ROS:

```bash
pip install pytest numpy opencv-contrib-python
PYTHONPATH=src/drone_toolkit:src/drone_estimation:src/drone_control:src/drone_vision pytest src/*/test
```

## Mission

`controller_node` runs SEARCH → APPROACH → ALIGN → (DESCEND → TOUCHDOWN | RELEASE → RETREAT → LAND) → DONE.
`delivery_mode: land` (default, current goal) lands on the target; `release` triggers the payload
mechanism instead. ALIGN is an uncertainty gate: horizontal error and the filter's xy std must both be
under thresholds for `align_hold_time` before committing.

## Shared helpers: `drone_toolkit`

Pure-Python, importable without ROS (except `ros_conv`). Put anything two nodes need here.

| Module | Contents |
|---|---|
| `frames` | rotations, quaternions, yaw, camera↔body↔world (`R_cam_to_world(yaw, pitch_deg)`), Rodrigues |
| `camera` | `Pinhole`: project / back-project / ray / range-from-size / ground-plane intersection |
| `filters` | `LowPass`, `RateLimiter`, `MovingAverage`, `Debouncer`, `Watchdog` |
| `geometry` | angle wrap, horizontal distance, norm clip, lead point, intercept time, bearing, xy std from covariance |
| `ros_conv` | Odometry/Pose/Twist ↔ numpy, `make_odom`, `make_twist`, `pose_from_R_t` |

## Topic contract

| Topic / service | Type | Producer → consumer |
|---|---|---|
| `/camera/image_raw`, `/camera/camera_info` | sensor_msgs | driver → vision |
| `/drone/odom` | nav_msgs/Odometry | driver → estimator, controller |
| `/target/detection` | drone_msgs/TargetDetection (camera frame, with covariance) | vision → estimator |
| `/target/state` | drone_msgs/TargetState (odom frame, pos+vel+cov) | estimator → controller |
| `/cmd_vel` | geometry_msgs/Twist (body frame) | controller → driver |
| `/delivery/status` | drone_msgs/DeliveryStatus | controller → logger |
| `/release` | drone_msgs/srv/Release | controller → actuator |
| `/drone/takeoff`, `/drone/land`, `/drone/emergency`, `/mission/start` | std_srvs/Trigger | operator → driver / controller |

Any driver that honours this contract (Tello, UAVs@Berkeley quad via MAVROS/PX4 bridge) plugs in unchanged.
