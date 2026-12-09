# Running the Flight Stack

How to start the nodes on the Pi, what a normal flight looks like in the logs, and what to do when something says otherwise.

## One-time setup

1. **Workspace:** overlay `~/camera_ws` (for `camera_ros`), and have `px4_msgs` pinned to PX4 v1.17 in the workspace or an underlay. For the gripper, `sudo apt install python3-serial`. Build:

   ```bash
   colcon build --packages-select interfaces perception bringup estimation mission gripper
   ```

2. **`src/bringup/config/flight.yaml`:** fill in the tape-measure values and the day's target. Write decimals (`0.2`, not `0`).

   | Parameter | Value |
   |---|---|
   | `reference_height` | IMU height above the ground, drone on the pad (m) |
   | `camera_offset` | Camera lens from the IMU: forward, right, down (m) |
   | `dot_radius` | Radius of the target's red center dot (m). 10% off makes the handover height about 10% off |
| `camera_rotation` | Already set: corrects a 1.2° forward, 1.3° right camera tilt fitted from flight data. Refit it after changing the camera mount, the calibration or PX4's level calibration |
   | `gripper_offset` | Claw's center from the IMU: forward, right (m), under `mission`. The claw, not the IMU, lands on the target's center, on every flight. Leave it out to land the IMU there |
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

## WiFi hotspot

The Pi hosts its own 5 GHz network (the RC link is on 2.4 GHz). Join it from the laptop, then `ssh uavs@10.42.0.1`.

**Create it once**, connected to the Pi over Ethernet: this takes over the Pi's WiFi, so an SSH session over WiFi drops. It also starts the hotspot.

```bash
sudo nmcli device wifi hotspot ifname wlan0 con-name pi-ap ssid "<network name>" password "<password>" band a
```

| Task | Command on the Pi |
|---|---|
| Check | `nmcli -f NAME,DEVICE,ACTIVE,AUTOCONNECT connection show` |
| Start | `sudo nmcli connection up pi-ap` |
| Start at every boot | `sudo nmcli connection modify pi-ap connection.autoconnect yes connection.autoconnect-priority 10` |
| Stop (until the next boot, if it starts at boot) | `sudo nmcli connection down pi-ap` |
| Stop starting at boot | `sudo nmcli connection modify pi-ap connection.autoconnect no` |

- **Reading the check:** no `pi-ap` row means the hotspot hasn't been created. `ACTIVE` is `yes` while it's on, and `AUTOCONNECT` is `yes` if it starts at boot.
- **To turn it off for good,** run "Stop starting at boot", then "Stop".
- **While it's on, the Pi can't join another WiFi network.** Stopping it also drops any SSH session that uses it.
- **If it won't start on 5 GHz,** the Pi's WiFi country may not be set. Add `cfg80211.ieee80211_regdom=US` to the end of the single line in `/boot/firmware/cmdline.txt` and reboot.

## Starting

Source ROS, `~/camera_ws/install/setup.bash` and the workspace in every terminal. Run them in tmux, so a dropped connection doesn't stop them.

| Terminal | Command | Ready when |
|---|---|---|
| PX4 bridge | `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600` | `ros2 topic list` shows `/fmu/out/vehicle_status_v1` |
| Flight stack | `ros2 launch bringup flight.launch.py end:=transit target_lat:=<deg> target_lon:=<deg> params_file:=<path to src/bringup/config/flight.yaml>` | Mission logs `Ready: arm to start the mission` |
| Recording | See [Recording](#recording) | Recorder logs `All requested topics are subscribed` |

Passing `params_file` points at the source copy of `flight.yaml`, so edits apply without rebuilding. `target_lat` and `target_lon` override the file's coordinate; give both or neither. Then **the pilot arms**, and the drone takes off 5 s later.

`end` sets how far the flight goes (default `transit`):

| `end` | Flight | Testing ladder step |
|---|---|---|
| `transit` | Fly to the coordinate, hover 10 s, land there | 5. Offboard, no vision |
| `align` | Hold over the target at 12 m for 10 s, land | 6. Vision, no descent |
| `descend` | Descend over the target to 4 m, hold 10 s, land | 7. Partial descent |
| `land` | Land on the target, open the claw, then fly back to where the pilot armed and land there | 8. Full landing |

After landing on the target, the claw opens (`release_after_landing`) and the drone flies back (`return_after_landing`). Both are on by default; turn either off on the launch command, e.g. `return_after_landing:=false`, or in `flight.yaml`. With the claw opening, the gripper node starts too.

### Recording

```bash
ros2 bag record -o ~/bags/flight_$(date +%Y%m%d_%H%M%S) \
  /rosout /mission/state \
  /camera/image_raw/compressed /camera/camera_info \
  /target_detection /target_estimate \
  /fmu/in/trajectory_setpoint \
  /fmu/out/vehicle_attitude /fmu/out/vehicle_local_position_v1 \
  /fmu/out/vehicle_status_v1 /fmu/out/vehicle_land_detected \
  /fmu/out/vehicle_gps_position /pickup_detection /pickup_estimate /gripper/state
```

- **Pickup flights:** also record `/pickup_detection /pickup_estimate /gripper/state /mission/leg`.
- **Before arming,** wait for `All requested topics are subscribed`. If it never appears, some topics aren't being recorded: check that this terminal sourced the workspace and that the bridge and flight stack are running.
- **After landing,** stop with a single Ctrl-C and wait for the prompt before cutting power, or the bag may be left incomplete.
- **Space:** about 0.5–0.9 GB per minute, nearly all camera images. Check with `df -h ~`, and leave out `/camera/image_raw/compressed` if it's short.

## A normal flight

Each state change is logged as `OLD -> NEW: reason` and published on `/mission/state`.

| State | Drone | Log lines to expect |
|---|---|---|
| PREFLIGHT | On the pad | `Not ready: <reason>` until ready, then `Ready: arm to start the mission` |
| ARMED | Armed on the pad for 5 s | `Taking off in 5 s` … `Taking off in 1 s` |
| TAKEOFF | Switches to offboard, climbs to 12 m at 1.5 m/s | `Sent offboard command to PX4`, `In offboard: climbing` |
| TRANSIT | Flies to the target coordinate at 3 m/s, slowing down over the last 4–5 m | |
| ACQUIRE | Hovers until the target estimate is valid (up to 20 s) | Estimator: `Estimate valid: (N, E) +- σ m` |
| ALIGN | Moves the claw over the estimate at 1 m/s, slowing as it arrives, until it has stayed within 0.3 m for 1 s (after 10 s, as soon as it's within 0.3 m) | |
| DESCEND | Descends at 1 m/s, 0.5 m/s below 4 m, following the estimate. Below about 3.5 m the height comes from the center dot | Estimator: `Measuring height from the center dot: ...`. If over 1 m off: `holding height to re-align` |
| LAND | Below 0.8 m (2 m if the dot never gave the height), PX4 lands in place and disarms | `Sent land command to PX4`, `LAND -> RELEASE: landed on the target and disarmed` |
| RELEASE | Opens the claw, disarmed on the target. Waits up to 10 s for the gripper, then goes on anyway | `Asking the gripper to release`, `Gripper: claw open`, `RELEASE -> REARM: claw open; arming again to fly back to the launch point, N m away` |
| REARM | Switches to offboard and **arms itself**, about 2 s after the claw opens | `Sent offboard command`, `Sent arm command`, `Armed in offboard: climbing` |
| TAKEOFF, TRANSIT | Climbs to 12 m, flies back to where the pilot armed, and waits there until within 0.3 m (5 s at most). No detector runs | `REARM -> TAKEOFF: climbing to fly back to the launch point`; detectors: `idle` |
| LAND | PX4 lands in place and disarms | `TRANSIT -> LAND: 0.12 m from the launch point`, `LAND -> DONE: landed back at the launch point and disarmed` |

**Stay clear of the drone on the target: it arms again by itself.** It only does so after PX4 has landed and disarmed by itself. If the pilot disarms or kills it during the landing, it stays on the ground with the claw shut. Switching modes while it sits on the target also keeps it there for good.

Other nodes, in order:

- **Detector:** `Using calibration for 1280x720`, then `/target_detection` at about 30 Hz.
- **Estimator:** `Camera offset [...] m, reference point ... m above the ground when landed` (check these are your values), `PX4 clock offset: ...`, `Landed: recording the ground height`, and at takeoff `Took off: ground fixed at Down = ...`.

## Stopping and taking over

| Who | How | Result |
|---|---|---|
| Pilot, during the countdown | Disarm | Back to PREFLIGHT; arming again restarts the countdown |
| Pilot, in flight | Switch flight mode | OVERRIDDEN: the mission sends nothing more. Restart the launch to fly again |
| Operator | `ros2 service call /mission/abort std_srvs/srv/Trigger` | Before takeoff, or on the target: mission stops. In flight: PX4 returns to launch |
| Pilot, on the target | Switch flight mode before it arms again | OVERRIDDEN: it stays on the ground |
| Mission | Target not found in 20 s, or lost for 2 s above 2 m | ABORT: climbs to 12 m, retries once, then returns to launch |
| Mission | Target lost for 1 s below 2 m (`end:=land`) | LAND: PX4 lands in place |
| PX4 | Failsafe, or offboard setpoints stop for 1 s | PX4's own failsafe action; the mission stops |

On the way back, PX4's home is the target, not the launch point: PX4 sets home wherever it arms. So an abort or a failsafe RTL then goes back to the target and lands there.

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
| `Center dot puts the ground N m below the pad: ignoring it` | estimator | Check `dot_radius`. If it's right, the target is over 2 m above or below the pad, or PX4's height drifted: raise `max_ground_difference` |

## Pickup

Given a pickup coordinate, the drone first picks up the box from its GCP, then lands on the target and lets go of it. Without one, nothing about the landing changes.

**How the GCP is found:** black and white are both colorless, so the GCP is a colorless square on the grass, and its four corners give the center. Like the bullseye, there's assumed to be one GCP in the flying area. It's reported with or without the box on it, which is how VERIFY sees that the box is gone.

### Setup

1. **Pico:** runs MicroPython with `tools/pico/main.py` as its `main.py` (servo on GP0). It takes one number `z` per line and turns the servo to asin(z / 70), 0–90°; see `gripper/protocol.py`. Set `open_z` and `grip_z` under `gripper` in `flight.yaml`, then test from the Pi with `ros2 run gripper gripper --ros-args --params-file <flight.yaml>` and `ros2 service call /gripper/release std_srvs/srv/Trigger` (then `/gripper/grip`). On a Mac the Pico shows up as `/dev/cu.usbmodem…`, on the Pi as `/dev/ttyACM0`.
   - **When the Pico restarts, the servo goes to 0°** (z = 0): at power-up, after a power dip, or after a soft reset. Make 0° the closed position, or a restart in flight drops the box. Power the servo from a 5 V supply of its own (shared ground with the Pico), so its current spikes can't reset the Pico.
   - **To read or change the code on the Pico,** stop its program with Ctrl-C (`mpremote` does this too). The claw doesn't move. Restarting it with Ctrl-D moves the servo to 0°.
2. **Fixed port name:** the Pico can come up as `/dev/ttyACM0` or `ACM1`. Add a udev rule, then set `port: /dev/pico` under `gripper` in `flight.yaml`:

   ```bash
   echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="2e8a", SYMLINK+="pico"' | sudo tee /etc/udev/rules.d/99-pico.rules
   ```

   ```bash
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```

3. **`flight.yaml`, measured:**

   | Parameter | Section | Value |
   |---|---|---|
   | `gripper_offset` | `mission` | Claw's center from the IMU: forward, right (m). The mission puts the claw, not the IMU, over the box and the target, with a pickup or without |
   | `gripper_jaw_axis_deg` | `mission` | Which way the jaws close, degrees clockwise from the nose: 0 if front to back, 90 if side to side. Set, the drone turns over the box so the jaws close across its short side. Left out, it keeps the heading it armed with |
   | `gcp_side` | `pickup_detector` | The GCP's side (m): 0.6 for the numbered GCPs. The black number on it is fine |
   | `box_length`, `box_width`, `box_height` | `pickup_detector` | The box (m). The pickup estimator takes the box's size from here |
   | `ignore_regions` | `pickup_detector` | Where the landing legs are in the image (pixels). Their red stripes look like the box. Recheck after mounting the claw, and add it if it shows |
   | `pickup_land_height` | `mission` | Where the claw is lined up over the box, the last height the box is in view: see below. From there the mission steers down slowly (FINAL) and hands PX4 the last 5 cm |

4. **`pickup_land_height`:** the box drops off the top of the image once the camera is (claw-to-camera distance + half the box length) ÷ 0.65 above the box's top. With the claw at the IMU, that's (0.215 + 0.035) ÷ 0.65 = 0.38 m above the box, 0.48 m above the ground. Landed, the camera is about 0.15 m up, so that's 0.33 m above the landed height. The default 0.4 m leaves a little margin. If the claw sits farther from the camera, raise it.

### Launching and testing

Add `pickup_lat:=<deg> pickup_lon:=<deg>` to the launch command (or set them under `mission` in `flight.yaml`). The pickup detector, a second estimator (`pickup_estimator`) and the gripper node start too. `pickup_end` sets how far the pickup goes; `end` then applies to the target as before.

| `pickup_end` | Flight | When `end` matters |
|---|---|---|
| `transit` | Fly to the box at 6 m, hover 10 s, land there | |
| `align` | Hold over the box at 6 m for 10 s, land | |
| `descend` | Descend over the box to 1.5 m, hold 10 s, land. Shows the turn to the box | |
| `land` | Land on the box with the claw open | |
| `grip` | Land on the box and close the claw | |
| `deliver` (default) | All of it, then on to the target | Yes |

### A normal pickup flight

| State | Drone | Log lines to expect |
|---|---|---|
| TAKEOFF, TRANSIT | Climbs to 6 m and flies to the box, opening the claw on the way. Only the pickup detector runs until VERIFY is done | `Asking the gripper to release`, `Gripper: claw open`; `target_detector`: `Mission on the pickup leg: idle until the deliver leg` |
| ACQUIRE, ALIGN | Finds the GCP, puts the claw over it. Won't descend until the claw has opened | Pickup estimator: `Estimate valid` |
| DESCEND | Below about 2.5 m follows the box itself; the height comes from its size. Once the box is in view, turns at 15°/s so the jaws close across its short side, whichever way is shorter (at most 90°). Slows over the last 1.25 m, arriving at 0.4 m at about 0.1 m/s, and waits there until the claw has stayed within 5 cm of the box and within 5° of square to it for 1 s (10 s at most) | Pickup estimator: `Measuring height from the box`, `The box points N deg from north`; `Still N m and M deg off the box after 10 s: going down anyway` if it never got that close |
| FINAL | Comes down at 0.2 m/s, holding the box's position once the camera loses it. Whenever the claw is more than 5 cm off, it stops coming down until the claw is back within 2.5 cm (20 s of that in total) | `DESCEND -> FINAL: claw over the box at 0.39 m`; `Still N m off the box after stopping for 20 s on the way down: going down anyway` |
| LAND | 5 cm above the landing (or once it stops coming down), PX4 touches down and disarms | `FINAL -> LAND: 0.05 m above the landing` or `stopped coming down at N m` |
| GRIP | Closes the claw, if it landed within 10 cm of the box by PX4's position. Farther off, it leaves the claw open, **arms itself**, climbs back to 6 m and comes down on the box again (once) | `LAND -> GRIP: landed on the box and disarmed`, `Gripper: claw closed`; or `LAND -> REARM: landed N m from the box, too far to grip it: taking off to try again (retry 1 of 1)` |
| REARM | Switches to offboard and arms itself | `Sent offboard command`, `Sent arm command`, `Armed in offboard: climbing` |
| VERIFY | Climbs to 2 m and looks at the GCP for 3 s | `Box picked up: the GCP is empty in N of M frames`. If the box is still there in at least half: lands and tries once more |
| TAKEOFF … LAND | The usual landing on the target, at 12 m. The bullseye detector takes over from the pickup detector | `target_detector`: `Mission on the deliver leg: detecting`; `pickup_detector`: `… idle until the pickup leg` |
| RELEASE … LAND | Opens the claw and flies back, as in [A normal flight](#a-normal-flight) | `LAND -> RELEASE`, `RELEASE -> REARM: box released; arming again to fly back …` |

**The mission only closes the claw or arms again after PX4 has landed and disarmed by itself.** If the pilot disarms or kills the drone, or switches modes while it re-arms, the mission stops for good. An `/mission/abort` on the ground just stops it.

### Messages that need action

| Message | Fix |
|---|---|
| `Gripper service /gripper/grip not available` | Start the gripper node; check `ros2 node list` |
| `Pico not answering yet` (gripper) | Check the USB cable and `port`; `ls /dev/ttyACM*` |
| `The Pico's program has stopped` (gripper) | A stray Ctrl-C ended it. Restart it (unplug and plug in, or Ctrl-D in a serial terminal); the claw moves to 0° |
| `ValueError: Set open_z and grip_z` (gripper) | Fill them in under `gripper` in `flight.yaml` |
| `ALIGN -> ABORT: the claw did not open` | The gripper didn't confirm in 10 s: test it with `ros2 service call` |
| `GRIP -> DONE: the claw did not close` | Same; the drone stays on the box |
| `LAND -> DONE: landed N m from the box, too far to grip it, out of retries` | It missed twice and stays on the ground with the claw open. Calmer air helps most; `max_pickup_retries` allows more tries |
| `DESCEND -> FINAL: lost sight of the box at N m: steering down on where it was` | Nothing: waiting at 0.4 m, the box left the camera's view for a second, usually because the drone slid. It goes down on the box's last position |
| `DESCEND -> LAND: target lost at N m` | Below 2 m, before the wait at 0.4 m, the box and the GCP went out of view for a second: PX4 lands from there, and the claw only closes if that happens to be within 10 cm of the box |
| `REARM -> DONE: PX4 would not switch to offboard and arm` | Read the reason in QGroundControl; the drone stays on the box |
| `The box is still on the GCP …` | Check `gripper_offset`, `gripper_jaw_axis_deg` and the claw's reach. After one retry, the drone goes on to the target anyway and still opens the claw there |
| `Saw the GCP in only N frames: could not check for the box` | Goes on to the target. Check the camera's view of the GCP from 2 m |
| `ACQUIRE -> ABORT: target not found` with the GCP in the video | Check its colors in a frame: white must be white, and black gray or bluish, not green. Read `ColourGains` and `ColourTemperature` from `/diagnostics` (record it); white balance should be locked at about 5000 K (see Camera setup in PLAN.md) |

### Settings for the last meter

Under `mission` in `flight.yaml`; these are the defaults. On 12/6 the wind faded below half a meter and the drone, still leaning into it, slid 0.2–0.4 m as it came down. These make it arrive slowly, wait until it's over the box, and stop coming down when it slides off.

| Parameter | Default | What it does | 0 means |
|---|---|---|---|
| `align_decel` | 0.5 m/s² | Slows the sideways move over the target (the box or the bullseye) as it arrives | Full speed, then stop |
| `align_settle_time` | 1 s | Descends only after staying within `align_radius` this long | Descend the moment it's within it |
| `pickup_hold_decel` | 0.1 m/s² | Slows the descent toward `pickup_land_height` | 0.5 m/s all the way |
| `pickup_settle_time` | 1 s | The claw must stay over the box, square to it, this long before FINAL | Go on the moment it's there |
| `pickup_settle_timeout` | 10 s | Longest wait there before going down anyway | |
| `pickup_final_wait` | 20 s | Longest total stop in FINAL with the claw off the box | Never stop |
| `pickup_final_speed` | 0.2 m/s | FINAL's descent. Slower gives PX4 more time to hold its place; the check for resting on something allows for it | PX4 lands from `pickup_land_height` |
| `pickup_grip_radius` | 0.1 m | Landed farther than this from the box, the claw stays open and the drone goes around | Always close the claw |
| `max_pickup_retries` | 1 | Go-arounds and retries after the box is left behind, together | None |

### On the desk

`ros2 run perception detect_pickup <photo> [output prefix]` finds the GCP and the box in a photo, and writes the masks and an overlay with every GCP outline found. It assumes the flight camera's lens, so photos from other cameras give rough positions. With `--list`, it reads one image path per line from stdin and prints one result line per image, for running over many frames.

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
| Python tests, one package at a time | `cd src/mission && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest test` (same for `src/estimation` and `src/gripper`) |
| Pickup detector tests (rendered camera images) | Build with `-DBUILD_TESTING=ON`, then `./build/perception/test_pickup_detector` |

## Miscellaneous

```bash
rsync -avP --append-verify --timeout=60 \
    -e "ssh -o ServerAliveInterval=15 -o ServerAliveCountMax=3" uavs@rpi0.local://home/uavs/bags/<bag file name> ~/Desktop/eecs106a-final-project/bags
```
