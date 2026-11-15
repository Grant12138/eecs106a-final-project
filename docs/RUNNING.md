# Running the Flight Stack

How to start the nodes on the Pi, what a normal flight looks like in the logs, and what to do when something says otherwise.

## One-time setup

1. **Workspace:** overlay `~/camera_ws` (for `camera_ros`), and have `px4_msgs` pinned to PX4 v1.17 in the workspace or an underlay. Build:

   ```bash
   colcon build --packages-select interfaces perception bringup estimation mission
   ```

2. **`src/bringup/config/flight.yaml`:** fill in the tape-measure values and the day's target. Write decimals (`0.2`, not `0`).

   | Parameter | Value |
   |---|---|
   | `reference_height` | IMU height above the ground, drone on the pad (m) |
   | `camera_offset` | Camera lens from the IMU: forward, right, down (m) |
   | `target_lat`, `target_lon` | Target coordinate (degrees). Here or on the launch command; the mission refuses to run without them |

3. **PX4 parameters (QGroundControl → Parameters):**

   | Parameter | Value |
   |---|---|
   | `COM_OF_LOSS_T` | 1.0 s: offboard setpoints missing this long triggers the action below |
   | `COM_OBL_RC_ACT` | 0, Position mode: the drone holds and the pilot has control |
   | `GF_MAX_VER_DIST` | 15 m |
   | `GF_MAX_HOR_DIST` | Larger than the target's distance from takeoff |
   | `GF_ACTION` | 2 (Hold) or 3 (Return) |
   | `COM_DISARM_PRFLT` | At least `takeoff_delay` + 5 s (default 10 s) |
   | `EKF2_IMU_POS_*`, `EKF2_GPS_POS_*` | IMU 0; GPS antenna measured from the IMU |

## Starting

Source ROS, `~/camera_ws/install/setup.bash` and the workspace in every terminal.

| Terminal | Command | Ready when |
|---|---|---|
| PX4 bridge | `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600` | `ros2 topic list` shows `/fmu/out/vehicle_status_v1` |
| Flight stack | `ros2 launch bringup flight.launch.py end:=transit target_lat:=<deg> target_lon:=<deg> params_file:=<path to src/bringup/config/flight.yaml>` | Mission logs `Ready: arm to start the mission` |
| Recording | `ros2 bag record /rosout /mission/state /target_detection /target_estimate /fmu/out/vehicle_attitude /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v1 /fmu/out/vehicle_land_detected` | |

Passing `params_file` points at the source copy of `flight.yaml`, so edits apply without rebuilding. `target_lat` and `target_lon` override the file's coordinate; give both or neither. Then **the pilot arms**, and the drone takes off 5 s later.

`end` sets how far the flight goes (default `transit`):

| `end` | Flight | Testing ladder step |
|---|---|---|
| `transit` | Fly to the coordinate, hover 10 s, land there | 5. Offboard, no vision |
| `align` | Hold over the target at 12 m for 10 s, land | 6. Vision, no descent |
| `descend` | Descend over the target to 4 m, hold 10 s, land | 7. Partial descent |
| `land` | Land on the target | 8. Full landing |

## A normal flight

Each state change is logged as `OLD -> NEW: reason` and published on `/mission/state`.

| State | Drone | Log lines to expect |
|---|---|---|
| PREFLIGHT | On the pad | `Not ready: <reason>` until ready, then `Ready: arm to start the mission` |
| ARMED | Armed on the pad for 5 s | `Taking off in 5 s` … `Taking off in 1 s` |
| TAKEOFF | Switches to offboard, climbs to 12 m at 1.5 m/s | `Sent offboard command to PX4`, `In offboard: climbing` |
| TRANSIT | Flies to the target coordinate at 3 m/s | |
| ACQUIRE | Hovers until the target estimate is valid (up to 20 s) | Estimator: `Estimate valid: (N, E) +- σ m` |
| ALIGN | Moves over the estimate at 1 m/s until within 0.3 m | |
| DESCEND | Descends at 1 m/s, 0.5 m/s below 4 m, following the estimate | If over 1 m off: `holding height to re-align` |
| LAND | Below 2 m, PX4 lands in place and disarms | `Sent land command to PX4`, `LAND -> DONE: landed and disarmed` |

Other nodes, in order:

- **Detector:** `Using calibration for 1280x720`, then `/target_detection` at about 30 Hz.
- **Estimator:** `Camera offset [...] m, reference point ... m above the ground when landed` (check these are your values), `PX4 clock offset: ...`, `Landed: recording the ground height`, and at takeoff `Took off: ground fixed at Down = ...`.

## Stopping and taking over

| Who | How | Result |
|---|---|---|
| Pilot, during the countdown | Disarm | Back to PREFLIGHT; arming again restarts the countdown |
| Pilot, in flight | Switch flight mode | OVERRIDDEN: the mission sends nothing more. Restart the launch to fly again |
| Operator | `ros2 service call /mission/abort std_srvs/srv/Trigger` | Before takeoff: mission stops. In flight: PX4 returns to launch |
| Mission | Target not found in 20 s, or lost for 2 s | ABORT: climbs to 12 m, retries once, then returns to launch |
| PX4 | Failsafe, or offboard setpoints stop for 1 s | PX4's own failsafe action; the mission stops |

## Messages that need action

| Message | Node | Fix |
|---|---|---|
| `Not ready: No RTK fixed solution` | mission | Wait for RTK fixed. For tests without RTK, set `require_rtk_fix: false` |
| `Not ready: PX4 has no global reference...` | mission | Wait for a GPS fix |
| `Target coordinate is N m away` | mission | Check `target_lat` and `target_lon` |
| `Armed, but not starting: <reason>` | mission | Fix the reason, disarm, arm again |
| `PX4 did not switch to offboard` | mission | Read the reason in QGroundControl, disarm, arm again |
| `ValueError: Set the target_lat and target_lon parameters` | mission (exits) | Pass `target_lat:=` and `target_lon:=`, or fill in `flight.yaml` |
| `camera_info has no usable calibration` | detector | Check the calibration file in `perception.launch.py` |
| `Image is WxH but the calibration is for ...` | detector | Calibration is for another resolution |
| `Ground height unknown` | estimator | The node started after takeoff. Restart it with the drone on the ground |
| `No PX4 attitude or position at the frame's capture time` | estimator | PX4 topics missing or late: check the bridge |
| `Sightings kept disagreeing with the estimate` | estimator | Possible false detections: check the bag |

## Logs

| Where | What |
|---|---|
| `~/.ros/log/*.log` | One file per node. Python nodes are named after Python, so search: `grep -l "\[mission\]" ~/.ros/log/*.log` |
| `~/.ros/log/<date>-<host>-<pid>/launch.log` | Everything one `ros2 launch` started |
| The bag's `/rosout` | Every node's log, timed with the flight data |
| PX4 SD card | PX4's flight log: QGroundControl → Analyze Tools → Log Download, view in Flight Review |

## Camera calibration

Uses the Boston Dynamics ChArUco board (9 × 4 squares, `DICT_4X4_50`, OpenCV's legacy layout). Calibrate the camera exactly as it flies: full-view `sensor_mode` (patched `camera_ros`), 1280×720, and focus locked if the module has autofocus.

1. **Measure the board:** one square's side and one marker's side, in meters.
2. **Record on the Pi**, with `perception.launch.py` running, moving the board between saves. Cover every part of the image, especially the corners and edges, tilt the board up to about 45°, and vary the distance:

   ```bash
   python3 tools/calibration/record_frames.py ~/calibration_frames --interval 1.5 --count 60
   ```

   If frames save much slower than every 1.5 s, add `--compressed` (set the camera's `jpeg_quality` to 100 first).
3. **Copy to the Mac and compare lens models**, in the pixi shell. It also saves `coverage.png`, showing where corners landed:

   ```bash
   python ../tools/calibration/calibrate_charuco.py <frames folder> --square <m> --marker <m>
   ```

   Pick the model with the lowest held-out RMS (aim for under 0.5 px); `fx` should be about 520–550 in the full view. Only `k2`, `plumb_bob` and `rational` work with the detector.
4. **Write the result** and point `camera_info_url` in `perception.launch.py` at it instead of `camera_info_nominal.yaml`:

   ```bash
   python ../tools/calibration/calibrate_charuco.py <frames folder> --square <m> --marker <m> --write plumb_bob --output src/bringup/config/camera_info.yaml
   ```

## On the Mac

The Mac has no `camera_ros` and no `px4_msgs`, so the full stack doesn't run there. What does, in the pixi shell from `ros_ws`:

| Task | Command |
|---|---|
| Build (the flags are needed once per fresh `build/`) | `colcon build --cmake-args -DCMAKE_SHARED_LINKER_FLAGS=-Wl,-dead_strip_dylibs -DCMAKE_EXE_LINKER_FLAGS=-Wl,-dead_strip_dylibs -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON` |
| Detector on a photo | `ros2 run perception detect_image <image> [output prefix]` |
| Python tests, one package at a time | `cd src/mission && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest test` (same for `src/estimation`) |
