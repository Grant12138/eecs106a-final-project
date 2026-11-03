# landing_perception

## target_estimator

`TargetDetection` + PX4 attitude and local position → `TargetEstimate` (target N, E in local NED).

For each detection: interpolate attitude (slerp) and position to `timestamp_sample`, undistort the pixel, intersect the ray with the ground plane `D = D_ground`, and feed the point to a 2D Kalman filter on a static position (a weighted mean that can follow slow EKF drift). Measurement noise follows the PLAN error budget and grows with height and off-nadir distance.

| Module | |
|---|---|
| `camera_model.py` | camera_info YAML → pixel/ray; `plumb_bob`, `rational_polynomial`, `equidistant` (fisheye). Returns `None` where undistortion does not reproject (wide-lens corners) |
| `geometry.py` | PX4 quaternions, camera pose, ray–ground intersection, error budget |
| `pose_history.py` | attitude/position buffers interpolated to exposure time; angular rate |
| `target_filter.py` | gating (3σ), validity after `n_valid` accepted, reset after `reset_after` rejections in a row |
| `target_estimator_node.py` | ROS 2 wiring; parameters in `config/target_estimator.yaml` |

Behaviour to know:

- `D_ground` is learned from local position only while `VehicleLandDetected.landed` is true, plus `origin_height_above_ground`. A node started in the air publishes nothing valid.
- Detections are dropped (counted in a log line every 5 s) when there is no pose at the exposure time, the drone is rotating faster than `max_angular_rate_dps`, undistortion fails, or the ray is near the horizon.
- `valid` stays true until the filter resets; the mission should check `timestamp_last_update` for target loss.
- `config/camera_nominal_1280x720.yaml` is a placeholder from the spec FOV, not a calibration.
- PX4 topic names are parameters without the version suffix; the node appends `_v<N>` from the message's `MESSAGE_VERSION` (on v1.17, local position is `/fmu/out/vehicle_local_position_v1`). Build against `px4_msgs` `release/1.17`.

Tilt test: turning the drone alone does not reveal a camera mount rotated about its optical axis; the estimate is wrong but stays put. Tilt and move the drone too. Sensitivity is about `h · tan(tilt) · 2 sin(error / 2)`, so at 1 m over the printout a 5° mount error moves the estimate only ~2 cm; small errors show up in the logging flight instead (see `test/test_geometry.py`).

## Tests

Pure Python, no ROS needed:

```
cd src/landing_perception && python3 -m pytest test
```
