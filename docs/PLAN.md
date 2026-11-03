# Autonomous Precision Landing: Project Plan

EECS 106A/206A Final Project

Demo on **Dec 10 & 11, 2026**

## Goal

Given a GPS coordinate that lies on the target, the drone takes off, flies there, finds the red bullseye with its downward camera, and lands with its center **within 1 m** of the bullseye center. Fully autonomous from takeoff to touchdown. The same task is part of a club competition.

Deferred until landing works: autonomous search over an area, human tracking.

## Requirements and assumptions

| | |
|---|---|
| Success | Drone lands ≤ 1 m from bullseye center |
| Target | White square with a red center dot and 5 red concentric rings, ~5 m diameter. |
| Target coordinate | The GPS coordinate of a point somewhere on the target will be provided |
| Altitude | Fly below 15 m above takeoff for baseline stack |
| Terrain | Flat throughout |
| Site | Outdoors with GPS/RTK; safety pilot with RC override |
| Airframe | Holybro X500 V2, Pixhawk 6C, RTK GPS; already flying manually |
| Compute | Raspberry Pi 5 |
| Camera | Arducam IMX708 wide (102° H × 67° V), fixed focus, mounted beneath the airframe pointing down |
| Software | Current stable PX4, ROS 2 Jazzy on Ubuntu 24.04. ROS code would send commands to the flight controller via XRCE-DDS bridge |

## Architecture

| Node | Does | Subscribes | Publishes |
|---|---|---|---|
| `target_detector` | Captures frames (libcamera), runs CV, stamps each detection with exposure time | camera | `TargetDetection`, throttled debug image |
| `target_estimator` | Pixel → ray → ground point in local NED; filters over time | `TargetDetection`, `VehicleAttitude`, `VehicleLocalPosition` | `TargetEstimate` |
| `mission` | Offboard state machine and safety checks | `TargetEstimate`, `VehicleLocalPosition`, `VehicleStatus` | `OffboardControlMode`, `TrajectorySetpoint`, `VehicleCommand` |
| `MicroXRCEAgent` | Bridges ROS 2 ↔ PX4 over serial (TELEM2, 921600 baud) | | |

Capture and CV run in one process so full frames never go through DDS. PX4 topics need best-effort QoS on the ROS side.

```
docs/                  plan, test procedures, calibration notes
src/
  landing_interfaces/  TargetDetection.msg, TargetEstimate.msg
  landing_perception/  target_detector, target_estimator
  landing_mission/     mission state machine
  landing_bringup/     launch files, params (YAML), calibration files
sim/                   Gazebo target model and world
tools/                 calibration, bag replay, detector-on-images
```

Pin `px4_msgs` to the flashed PX4 version (v1.17).

## Perception

Process at 1280×720, downscaled from the 2304×1296 binned mode, which keeps the full field of view (the 1536×864 mode is cropped). Assuming equal band widths, each red or white band is ~23 cm: ~8 px at 15 m in 1280×720, but only ~4 px in 640×360, where the bands blur together.

1. Lock exposure and white balance, tuned on site with the replica.
2. Find the white square, then search for red only inside it.
3. Red mask: brightness-normalized redness, e.g. `(r − max(g, b)) / brightness`, or HSV with the hue wrap. Morphological open/close.
4. Contours with hierarchy; undistort the contour points; `cv2.fitEllipse` on each.
5. Group ellipses that share a center. Score each group on: number of nested edges, radius ratios vs. the target spec, size vs. expected size at the current altitude, consistent shape, distance from where the GPS coordinate projects into the image.
6. Center pixel = center of the innermost well-fit ring.

v1 (week 2) is steps 1–3 plus the centroid of the red pixels. v2 (week 3) adds the ellipse grouping.

| Camera height | Visible | Center from |
|---|---|---|
| 12 → 4 m | Whole target | Ellipse group, cross-checked with red centroid |
| 4 → 2 m | Outer rings cut off by the frame | Inner rings that are still whole |
| < 2 m | Hand off to PX4 Land mode | Last estimate |

## Estimation

For each detection, with attitude `R_nb` and position `p_n` interpolated to the exposure time:

```
r_c    = undistort(u, v) as [x, y, 1]     ray in camera frame
r_n    = R_nb · R_bc · r_c                ray in local NED
c_n    = p_n + R_nb · t_bc                camera position in NED
s      = (D_ground − c_n.D) / r_n.D
target = c_n + s · r_n                    → (N, E)
```

- `R_bc`, `t_bc`: camera-to-body rotation and offset. If the image top points to the nose: x_cam = y_body, y_cam = −x_body, z_cam = z_body. Verify with the tilt test.
- `D_ground`: local Down recorded on the ground before takeoff, plus the height of the vehicle origin above the ground.
- Filter: weighted mean with variance ∝ altitude²; reject measurements > 3σ from the current estimate; valid after N consistent detections.
- PX4 FRD body / NED frames throughout; no ROS FLU/ENU conversions.

Error budget at 15 m (every term shrinks as the drone descends):

| Source | Assumed error | Ground error |
|---|---|---|
| Center pixel | 2 px at 1280 wide | ~6 cm |
| Attitude or camera-mount angle | 1° | ~26 cm |
| Altitude | 0.5 m, target 20° off-center | ~18 cm (≈ 0 once centered) |

## Mission state machine

| State | Action | Exit |
|---|---|---|
| PREFLIGHT | Wait for EKF and RTK fix; convert target lat/lon to local NED using PX4's reference lat/lon; record `D_ground` | Operator start |
| TAKEOFF | Stream setpoints, switch to Offboard, arm, climb to 12 m | Altitude reached |
| TRANSIT | Fly to the target coordinate at 12 m | Within 1 m of the coordinate |
| ACQUIRE | Hover until the estimate is valid | Valid → ALIGN; 20 s timeout → ABORT |
| ALIGN | Move over the estimate | Horizontal error < 0.3 m |
| DESCEND | Descend at 1 m/s to 4 m, then 0.5 m/s, tracking the estimate | < 2 m → LAND; error > 1 m → pause and re-align |
| LAND | `VEHICLE_CMD_NAV_LAND`: PX4 lands in place and disarms | Disarmed |
| ABORT | Target lost > 2 s or fault: hold, climb to 12 m, retry once; then RTL | |

Safety: the safety pilot can switch to Position mode at any time. Setpoints and heartbeat at ≥ 20 Hz. PX4 params: offboard-loss failsafe (`COM_OF_LOSS_T`, `COM_OBL_RC_ACT`), geofence (`GF_MAX_VER_DIST` = 15 m, horizontal limit), velocity limits.

## Calibration

- **Intrinsics:** ChArUco board in the exact flight sensor mode and resolution. Compare rational and fisheye models; aim for < 0.5 px RMS.
- **Extrinsics:** rotation from the mount, offset by tape measure, both verified by the tilt test.
- **PX4:** RTK base and rover, GPS antenna offset (`EKF2_GPS_POS_*`), uXRCE-DDS client on TELEM2.
- **Timing:** map libcamera's `SensorTimestamp` onto the clock of PX4 message timestamps; measure detection latency.

## Testing ladder

Each step passes before the next.

1. **Desk:** detector on photos and video of a 1:5 printed target. From 3 m it looks like the real target from 15 m.
2. **SITL:** PX4 + Gazebo with the down-camera X500 (`gz_x500_mono_cam_down`) and a textured target. Full mission, including target loss and timeouts.
3. **Tilt test (props off):** hold the powered drone over the printout and tilt and turn it. The estimated target N, E must stay put. This catches frame, mount and timing errors.
4. **Logging flight:** manual flight over the full-size replica with everything bagged; replay offline to tune.
5. **Offboard, no vision:** takeoff, transit, hover, land.
6. **Vision, no descent:** align over the target at 12 m.
7. **Partial descent:** descend to 4 m and hold.
8. **Full landing**, then repeated trials. Record landing error (tape measure, drone center to bullseye center), success rate, time to land.

Bag every flight: PX4 topics, detections, estimates, low-rate images.

## Schedule

| Week | Dates | Work | Milestone |
|---|---|---|---|
| 1 | Oct 26 – Nov 1 | Pi 5 OS, ROS 2, camera node, uXRCE-DDS link; SITL setup; print 1:5 target; intrinsics | Pi receives PX4 topics and timestamped frames; SITL drone flies Offboard |
| 2 | Nov 2 – 8 | Detector v1, estimator, mission state machine; Gazebo target | Vision landing in SITL |
| 3 | Nov 9 – 15 | Detector v2, timing, tilt test, logging flight | Estimate holds still in tilt test and in flight logs |
| 4 | Nov 16 – 22 | Ladder steps 5–6 on hardware | Aligned hover over target |
| 5 | Nov 23 – 29 (Thanksgiving) | Ladder steps 7–8 | First autonomous landing |
| 6 | Nov 30 – Dec 6 | Repeated trials, tuning, failure handling | Consistent landings within 1 m |
| — | Dec 7 – 10 | Code freeze, rehearsal | Demo Dec 10 |

## Roles

| Role | Owns | Person |
|---|---|---|
| Platform & Calibration | Pi setup, RTK, uXRCE-DDS link, sensor calibration, flight-test logistics | Grant |
| Perception | Detector, exposure settings, tuning on the replica | |
| Localization | Continuously localize the drone relative to the target | Zimu |
| Mission & control | Implement the mission state machine (see above) | |
| Simulation Testing | Gazebo world and target, bag replay, metrics, test procedures | Grant |

## Risks

| Risk | Mitigation |
|---|---|
| Camera stack on Ubuntu + Pi 5 | Do it in week 1; fallback is Raspberry Pi OS with ROS 2 in Docker |
| Attitude/timing mismatch | Tilt test; use detections only when the angular rate is low |
| Lighting and color shifts | Exposure and white balance locked and tuned on site; normalized redness |
| Rings blur at altitude | 1280×720 or a full-resolution crop around the target; red-centroid fallback |
| Limited flight time (weather, field access) | Book recurring field slots; lean on SITL and bag replay |
| Pi brownout | Dedicated 5 V / 5 A supply |
