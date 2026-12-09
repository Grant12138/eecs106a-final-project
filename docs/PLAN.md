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
| Target | White square with a red center dot and 4 red concentric rings (9 red/white edges), ~5 m diameter. |
| Target coordinate | The GPS coordinate of a point somewhere on the target will be provided |
| Altitude | Fly below 15 m above takeoff for baseline stack |
| Terrain | Flat throughout |
| Site | Outdoors with GPS/RTK; safety pilot with RC override |
| Airframe | Holybro X500 V2, Pixhawk 6C, RTK GPS; already flying manually |
| Compute | Raspberry Pi 4, Ubuntu 24.04 |
| Camera | Arducam IMX708 wide (102° H × 67° V), fixed focus, mounted beneath the airframe pointing down |
| Software | PX4 v1.17 (custom build adding the `crsf_rc` driver), ROS 2 Jazzy. ROS nodes talk to PX4 over the uXRCE-DDS bridge |
| Flight controller ports | TELEM2: Pi GPIO UART (`/dev/ttyAMA0`), uXRCE-DDS at 921600 baud. TELEM3: RadioMaster RP4 ELRS receiver, CRSF with telemetry |

## Architecture

| Node | Does | Subscribes | Publishes |
|---|---|---|---|
| `camera` | `camera::CameraNode` from the `camera_ros` package (standalone executable: `camera_node`). Drives the camera through libcamera; stamps each image with its capture time | | `/camera/image_raw`, `/camera/camera_info`, per-frame camera settings on `/diagnostics` |
| `target_detector` | Runs the CV on the newest frame (queue depth 1); keeps the image stamp. On a pickup flight, idles during the pickup leg | `/camera/image_raw`, `/mission/leg` | `TargetDetection` every frame (with a `detected` flag), throttled debug image |
| `target_estimator` | Ray → ground point in local NED; filters over time | `TargetDetection`, `VehicleAttitude`, `VehicleLocalPosition` | `TargetEstimate` |
| `mission` | Offboard state machine and safety checks | `TargetEstimate`, `VehicleLocalPosition`, `VehicleStatus` | `OffboardControlMode`, `TrajectorySetpoint`, `VehicleCommand`, `/mission/state`, `/mission/leg` (`pickup` or `deliver`, latched) |
| `pickup_detector` | Pickup only. Finds the GCP (one in the flying area): a colorless square on the grass with a black/white X inside (center where the diagonals cross), or its two white triangles found on their own (bright and colorless, so pale grass touching the GCP doesn't spoil the outline) with darker gray or bluish triangles between, since the black can look blue in sunlight; then the red box top itself up close. Idles once the mission is on the delivery leg | `/camera/image_raw`, `/mission/leg` | `TargetDetection` on `pickup_detection`, with `height_above_ground` set for the box, and which way its long side points |
| `pickup_estimator` | Pickup only. A second `target_estimator`: the box's size gives the height, like the dot, and it reports which way the box points (`box_yaw`) | `pickup_detection`, PX4 | `TargetEstimate` on `pickup_estimate` |
| `gripper` | Pickup only. Opens and closes the claw through its Pico over USB serial | | Services `/gripper/grip`, `/gripper/release` |
| `MicroXRCEAgent` | Bridges ROS 2 ↔ PX4 over serial (TELEM2, 921600 baud) | | |

- `camera` and `target_detector` are C++ components in one `component_container_mt` with intra-process communication, so frames are handed over by pointer, never serialized.
- Only one detector works at a time. Each skips frames while `/mission/leg` names the other leg (its `leg` parameter: `deliver` for `target_detector`, `pickup` for `pickup_detector`; empty to always run). Before the mission publishes a leg, or without a mission, both run. Running both cost the Pi too much: on 12/5 the bullseye detector fell from 23 Hz to 12 Hz.
- The estimator and mission are separate Python processes: their messages are small, and the mission keeps running if perception crashes.
- `TargetDetection` carries the undistorted center as a ray `(x, y)` (meaning `[x, y, 1]`), so the estimator starts from the ray.
- PX4 topics need best-effort QoS on the ROS side. PX4 v1.17 suffixes topics of versioned messages: `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_local_position_v1` (`vehicle_attitude` has no suffix). Copy names from `ros2 topic list`.

```
docs/                    plan, test procedures, calibration notes
ros_ws/                  colcon workspace (pixi.toml: Mac-only dev environment, not committed)
  src/
    perception/          C++: bullseye_detector library (OpenCV only), detect_image tool, target_detector component
    estimation/          Python: target_estimator
    landing_interfaces/  TargetDetection.msg, TargetEstimate.msg
    landing_mission/     Python: mission state machine
    landing_bringup/     launch files, params (YAML), calibration files
sim/                     Gazebo target model and world
tools/                   calibration, bag replay
```

Pin `px4_msgs` to the flashed PX4 version (v1.17).

## Perception

Process at 1280×720, downscaled from the 2304×1296 binned mode, which keeps the full field of view (the 1536×864 mode is cropped). Each red or white band is ~29 cm: ~10 px at 15 m in 1280×720, but only ~5 px in 640×360, where the bands are more likely to blur together. Edge radii are about (2k − 1)/17 of the outer radius, k = 1…9, measured from photos of the target.

1. Lock white balance (done 12/6) and, in steady light, exposure, tuned on site: let them settle on something gray, read the values from `/diagnostics`, then fix them (see Camera setup).
2. Find the white square, then search for red only inside it.
3. Red mask (implemented): redness = `(R − max(G, B)) / R`, ignoring pixels with R < 40; per-frame Otsu threshold, never below 0.25; morphological open then close with a 3 px kernel.
4. Find every contour (`RETR_LIST`), dropping small ones and ones that touch the frame edge; undistort the contour points; `cv::fitEllipse` on each. Reject a fit if its axis ratio is above 2.5 or its RMS error is above 5% of the radius, never below 1 px (adapted from He et al., *Drones* 7(3):209, 2023, which counts exact pixel overlap instead).
5. Group ellipses that share a center: starting from each ellipse, walk outward, adding an ellipse if its center is within 15% of its radius, never below 2 px, of the previous edge's center. The group with the most edges is the target, and at least 3 are required. Expected size and GPS projection stay out unless field tests show false detections.
6. Find the center dot: the innermost ellipse is the dot if the next two are 3 and 5 times as big, within 15%. Near the ground, where too few rings fit in the image, follow the dot alone: the ellipse within 25% of the last dot's size and one radius of its position, if that dot is at most 0.3 s old.
7. Center = center of the innermost ellipse in the group (or of the followed dot), converted to a ray. Confidence = edges found / 9.

Code: `perception` builds the detector as a ROS-free library (`bullseye_detector`), so it runs on a laptop. The `detect_image` tool runs it on one photo, prints the result and timing, and saves the redness, mask and overlay images. The ROS component wraps the library.

v1 (week 2) is steps 1–3 plus the centroid of the red pixels. v2 (week 3) adds the ellipse grouping.

| Camera height | Visible | Center from |
|---|---|---|
| 12 → 4 m | Whole target | Ellipse group, cross-checked with red centroid |
| 4 → 2 m | Outer rings cut off by the frame | Inner rings that are still whole |
| 2 → 0.8 m | Center dot, and inner rings until about 1.5 m | Center dot |
| < 0.8 m | Hand off to PX4 Land mode | Last estimate |

## Camera setup (Pi)

- **Driver:** `camera_ros` 0.7.0, built from source in `~/camera_ws` against Ubuntu's libcamera 0.2.0 (`libcamera-dev`, `libcamera-ipa`). The user must be in the `video` group. Our workspace overlays `~/camera_ws`.
- **Avoid the ROS binaries.** Keep `ros-jazzy-camera-ros` and `ros-jazzy-libcamera` uninstalled: their Raspberry Pi IPA module fails the signature check, runs in an isolated process, and crashes (`A list of V4L2 controls requires a ControlInfoMap`; camera_ros issue #140). Run rosdep with `--skip-keys="camera_ros libcamera"`.
- **Local patch:** in `src/ParameterHandler.cpp`, line 224, change `LIBCAMERA_VER_GE(0, 2, 0)` to `LIBCAMERA_VER_GE(0, 3, 0)`. `ControlList::MergePolicy` only exists from libcamera 0.3.
- **Parameters:**

  | Parameter | Value |
  |---|---|
  | `sensor_mode` | `"2304:1296"` |
  | Output size | `width: 1280`, `height: 720` |
  | `format` | `RGB888`; check that the image `encoding` is `bgr8` |
  | `FrameDurationLimits` | `[33333, 33333]` (30 fps) |
  | Exposure | Automatic for now: on 12/6 it kept to 0.8–1.6 ms at gain 1.12. To lock: `AeEnable: false`, `ExposureTime` (µs), `AnalogueGain`. libcamera 0.2 has no `ExposureTimeMode`. |
  | White balance | Locked: `AwbEnable: false`, `ColourGains: [2.11, 1.98]` (red, blue). Over plain grass the automatic one drifted to about 3600 K and turned the GCP's black blue; these are what it chose over a gray path in direct sun (about 5000 K). To retune in different light: unlock it, point the camera at something gray, and read `ColourGains` from `/diagnostics`. |

- **Timestamps:** `header.stamp` is the sensor capture time (when the first row starts exposing), converted by `camera_ros` to ROS time.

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
- `D_ground`: local Down recorded on the ground before takeoff, plus the height of the vehicle origin above the ground. PX4's height drifts in flight (off by −0.85 to +0.18 m at touchdown in the Nov 20–21 bags), so once the center dot is within 4 m its size gives `D_ground` instead: depth = real radius / (radius in pixels / focal length).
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
| TRANSIT | Fly to the target coordinate at 12 m, slowing at 1 m/s² over the last few meters (`transit_decel`) so stopping doesn't tilt the target out of view | Within 1 m of the coordinate, with the setpoint there |
| ACQUIRE | Hover until the estimate is valid | Valid → ALIGN; 20 s timeout → ABORT |
| ALIGN | Move the claw over the estimate, slowing as it arrives | Within 0.3 m for 1 s |
| DESCEND | Descend at 1 m/s to 4 m, then 0.5 m/s, tracking the estimate | < 0.8 m by the center dot (2 m by PX4's height without it) → LAND; target lost > 1 s below 2 m → LAND (sightings reach the mission 0.3–0.5 s after the image; no estimate at all for 2 s counts as lost too); error > 1 m → pause and re-align |
| LAND | `VEHICLE_CMD_NAV_LAND`: PX4 lands in place and disarms | Disarmed |
| ABORT | Target lost > 2 s (above 2 m in DESCEND) or fault: hold, climb to 12 m, retry once; then RTL | |

After landing on the target (`end` land), unless turned off (`release_after_landing`, `return_after_landing`), the mission flies back to where the pilot armed. It flies this leg itself rather than with PX4's RTL, because PX4 moves home to wherever it last armed.

| State | Action | Exit |
|---|---|---|
| RELEASE | Landed and disarmed by PX4: open the claw | Open, or 10 s → REARM; any other disarm → DONE, claw untouched |
| REARM | On the target: stream setpoints, switch to Offboard, arm | Armed in offboard → TAKEOFF; mode change → OVERRIDDEN |
| TAKEOFF, TRANSIT | Climb to 12 m, fly to the launch point (leg `return`: no detector runs) | Within 0.3 m, or 5 s after getting there → LAND |
| LAND | PX4 lands in place and disarms | DONE |

With a pickup coordinate, a pickup leg comes first: the same states at 6 m over the box (the claw, not the IMU, goes over it, as it does over the target), turning so the jaws close across the box's short side (if `gripper_jaw_axis_deg` is set). The descent slows over the last 1.25 m and waits at 0.4 m by the box's size until the claw has stayed within 5 cm and 5° of square for 1 s (10 s at most). Then FINAL steers down at 0.2 m/s in offboard, holding the box's position once the camera loses it, and hands over to PX4's land mode 5 cm above the landing (or as soon as it stops coming down): on 12/6 land mode drifted 18 cm when given the last 0.4 m. Without the box's height (1.5 m by PX4's height) PX4 lands from there.

The wind is why the last half meter is slow and careful. On 12/6 all three pickups missed, by 0.15–0.57 m: the drone leaned 5–8° into the wind, the wind faded below half a meter, and the lean carried it 0.2–0.4 m upwind in about 2 s while the mission kept going down. PX4 needs 4–5 s to stop such a slide and come back. So FINAL stops coming down whenever the claw is more than 5 cm off, until it's back within 2.5 cm (20 s in total), and the claw only closes if the drone landed within 10 cm of the box. Then:

| State | Action | Exit |
|---|---|---|
| GRIP | Landed and disarmed by PX4, within 10 cm of the box: close the claw | Claw closed → REARM; any other disarm → DONE |
| REARM | Stream setpoints, switch to Offboard, arm | Armed in offboard → VERIFY; mode change → OVERRIDDEN |
| REARM, TAKEOFF | Landed farther off: leave the claw open, arm, climb back to 6 m over the box (once) | At 6 m → ACQUIRE and the same landing; out of retries → DONE on the ground |
| VERIFY | Climb to 2 m, watch the GCP for 3 s | GCP seen empty → TAKEOFF to 12 m and the usual landing, RELEASE and return; box still there → land on it again (once); GCP not seen → go on |

Safety: the safety pilot can switch to Position mode at any time. Setpoints and heartbeat at ≥ 20 Hz. PX4 params: offboard-loss failsafe (`COM_OF_LOSS_T`, `COM_OBL_RC_ACT`), geofence (`GF_MAX_VER_DIST` = 15 m, horizontal limit), velocity limits.

## Calibration

- **Intrinsics:** ChArUco board in the exact flight sensor mode and resolution. Compare rational and fisheye models; aim for < 0.5 px RMS.
- **Extrinsics:** rotation from the mount, offset by tape measure, both verified by the tilt test.
- **PX4:** RTK base and rover, GPS antenna offset (`EKF2_GPS_POS_*`), uXRCE-DDS client on TELEM2.
- **Timing:** image stamps are already capture time in ROS time. Still to check: which clock the `px4_msgs` `timestamp` field uses, so the estimator can match detections to PX4 attitude and position. Also measure detection latency, and whether the first-row timestamp needs a fixed offset.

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
| 1 | Oct 26 – Nov 1 | Pi 4 OS, ROS 2, camera node, uXRCE-DDS link; SITL setup; print 1:5 target; intrinsics | Pi receives PX4 topics and timestamped frames; SITL drone flies Offboard |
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
| Localization | Continuously localize the drone relative to the target | |
| Mission & control | Implement the mission state machine (see above) | |
| Simulation Testing | Gazebo world and target, bag replay, metrics, test procedures | Grant |

## Risks

| Risk | Mitigation |
|---|---|
| An update breaks the camera stack (kernel, libcamera, camera_ros) | Working setup recorded under Camera setup. Before flight testing, `apt-mark hold` the kernel and libcamera packages and turn off unattended upgrades |
| Attitude/timing mismatch | Tilt test; use detections only when the angular rate is low |
| Lighting and color shifts | Exposure and white balance locked and tuned on site; normalized redness |
| Rings blur at altitude | 1280×720 or a full-resolution crop around the target; red-centroid fallback |
| Limited flight time (weather, field access) | Book recurring field slots; lean on SITL and bag replay |
| Pi brownout or overheating (both slow the CPU) | Dedicated 5 V / 3 A supply and a working fan; `vcgencmd get_throttled` should read `0x0` |
