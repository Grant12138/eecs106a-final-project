# Project Plan — Vision-Guided Autonomous Drone Delivery

EECS 106A/206A, Fall 2026. Source: [project_proposal.pdf](project_proposal.pdf).
Team: Yufan Cao, Grant Luo, Zimu Wang, Roy Yao, Yumi Zhao.

## 1. Goal and success criteria

| Tier | Deliverable | Metric |
|---|---|---|
| Must (realistic goal) | Autonomous **landing on** a stationary ArUco target (decided 10/20: land first, payload release later) | drone touches down within 20 cm of target center; success rate over N≥10 trials, completion time |
| Must, phase 2 | Payload **release** over the target (same pipeline, `delivery_mode: release`) | payload within 20 cm of target center |
| Should | Bullseye (concentric red circles) target detection; moving-target **tracking** | tracking error vs. ground truth; performance across target speeds |
| Could (reach) | Predictive control for moving targets; uncertainty-aware delivery (wait / reposition / abort); multi-target navigation | success rate under delayed / occluded observations |

## 2. Key dates

| Date | Event |
|---|---|
| 10/18 | Platform setup (proposal date; **already past** as of 10/20 — top priority this week) |
| 10/25 | ArUco detection working on live drone video |
| 11/01 | Static pose estimation; gripper/dropper v1 assembled |
| 11/09 | **Checkpoint 1** — all components verified independently; static visual servoing; bullseye detection |
| 11/16 | Dynamic target tracking (KF on position + velocity) |
| 11/23 | Predictive control; precision delivery trigger |
| 11/29 | **Checkpoint 2** — full stationary-target pipeline integrated and reliable |
| 11/23–12/03 | Research extensions, if core is stable |
| 12/03 | Final evaluation complete |
| early Dec | Final presentation / report / website |

## 3. System architecture (ROS 2)

```
camera (drone) ──► /image_raw ──► vision_node ──► /target/pose (PoseStamped + covariance)
                                                        │
                                                        ▼
                                                 estimator_node ──► /target/state (pos, vel, cov)
                                                        │
                                                        ▼
                      /drone/odom ─────────────► controller_node ──► /cmd_vel (Twist)
                                                        │  (state machine: SEARCH → APPROACH → ALIGN → DELIVER → RETREAT)
                                                        ▼
                                                 /delivery/release ──► actuator_node ──► servo (serial / GPIO)
```

Nodes (one package each, see §5):
- **drone_driver** — wraps the Tello SDK (or UAVs@Berkeley platform). Publishes image + odom/battery, subscribes to `/cmd_vel`, exposes takeoff/land services. Use an existing driver (`tello_ros` / `tello_driver`) if it builds on our ROS 2 distro; wrap it otherwise.
- **vision_node** — OpenCV ArUco detection + `solvePnP` → relative pose; later a bullseye detector (HSV threshold → contours → concentric-circle fit). Publishes per-detection covariance (reprojection error, marker pixel size) so the estimator can weight it.
- **estimator_node** — constant-velocity Kalman filter on target state in the world/odom frame. Handles missed detections (predict-only), reports covariance growth. This is where "uncertainty" lives.
- **controller_node** — PD visual servoing on relative error for static targets; adds velocity feed-forward + lead compensation for moving targets. Owns the mission state machine and the release decision (position error AND covariance below thresholds → release).
- **actuator_node** — servo release. Also a `mock` mode so software can be tested without hardware.
- **eval tools** — rosbag recording, trial logger (CSV of landing offset, time, success), plotting scripts.

## 4. Work breakdown and ownership (proposal roles → suggested leads)

| Workstream | Suggested lead | Tasks |
|---|---|---|
| Platform & driver | Grant | Tello bring-up, ROS 2 driver, camera calibration (intrinsics), latency measurement, safety procedures (netting, kill switch) |
| Perception | Roy | ArUco pipeline, bullseye detector, detection covariance, offline tests on recorded bags |
| Estimation & control | Yufan | KF, PD servoing, predictive control, state machine, simulation harness |
| Mechanical | Yumi | Gripper/dropper CAD, servo + driver electronics, payload selection (mass budget!), mounting |
| Integration, eval & extensions | Zimu | Launch files, trial logger, evaluation scripts, uncertainty-aware policy, multi-target navigation |

Everyone: weekly 1-hour sync; flight tests need ≥2 people (pilot + spotter).

## 5. Proposed repository layout

```
eecs106a-final-project/
├── README.md                 # overview, quickstart, demo video link
├── docs/                     # ALL documentation lives here
│   ├── project_proposal.pdf
│   ├── PROJECT_PLAN.md       # this file
│   ├── checkpoint1/          # slides / notes for 11/09
│   ├── checkpoint2/          # slides / notes for 11/29
│   ├── final/                # report, website source, poster
│   ├── decisions/            # short ADRs: platform choice, release mechanism, etc.
│   └── experiments/          # per-session logs: date, config, results
├── ros2_ws/
│   └── src/
│       ├── drone_toolkit/    # pure-Python helpers shared by all nodes: frames, camera, filters, geometry, ros_conv
│       ├── drone_bringup/    # launch files, params, URDF/TF, calibration yaml
│       ├── drone_driver/     # Tello / platform driver (or submodule of tello_ros)
│       ├── drone_vision/     # vision_node, detectors, calibration tools
│       ├── drone_estimation/ # estimator_node (KF)
│       ├── drone_control/    # controller_node, state machine, predictive control
│       ├── drone_actuation/  # actuator_node + firmware/ for the servo MCU
│       ├── drone_msgs/       # custom msgs (TargetState with covariance, DeliveryStatus)
│       └── drone_eval/       # trial logger, bag analysis, plotting
├── hardware/
│   ├── cad/                  # gripper/dropper source files + STL exports
│   ├── bom.md
│   └── wiring.md
├── sim/                      # (optional) lightweight 2D/3D sim for controller tuning
├── scripts/                  # setup.sh, record_bag.sh, run_trial.sh
└── data/                     # rosbags + trial CSVs, tracked in git (summaries also go in docs/experiments)
```

Conventions: one ROS 2 package per node; Python first (rclpy + OpenCV), C++ only if latency demands it; `main` protected, feature branches + PRs; every flight session gets a log in `docs/experiments/YYYY-MM-DD.md`.

## 6. Risks and mitigations

| Risk | Why it matters | Mitigation |
|---|---|---|
| **Tello payload / interface** | Tello has ~0 spare lift (~80 g AUW) and no GPIO or companion computer, so a servo release cannot be driven from the drone. **Deferred (10/20): we land on the target first; release is phase 2.** | Decide platform by **10/24**. Options: (a) UAVs@Berkeley quad with companion computer; (b) Tello + ultra-light passive release (e.g., magnet dropped by a Wi-Fi micro MCU such as an ESP32-C3 + micro servo, total < 15 g); (c) Tello for perception/control development only, delivery demo on the bigger quad. Record decision in `docs/decisions/`. |
| **Forward-facing camera** | Tello's RGB camera looks forward; ground targets exit the view during the final descent. Sim check (10/20): at 1 m height a 15 cm marker is detectable only ~2.6–3.5 m ahead; closer it leaves the bottom of the frame, farther it is too oblique. | Approach at a shallow angle, then descend on the Kalman estimate while blind (FSM already allows this below `blind_height`); or mount a small mirror/prism; or use the bigger quad with a down-facing camera. |
| Video latency (~100–200 ms on Tello Wi-Fi) | Destabilizes servoing | Measure latency in week 1; design controller gains with it; KF prediction compensates. |
| Indoor flight safety | Five people around a flying robot | Netted area, prop guards, mandatory spotter, kill command tested first. |
| Integration crunch | Classic failure mode | Mock nodes for every interface from day 1; integrate weekly, not at checkpoints. |
| Scope creep into research extensions | Core demo not reliable | Hard gate: no extension work until stationary delivery hits ≥80% success over 10 trials. |

## 7. This week (10/20 – 10/26)

1. Platform decision meeting; confirm Tello availability and UAVs@Berkeley access.
2. Tello bring-up in ROS 2: stream video, send `cmd_vel`, measure end-to-end latency.
3. Camera intrinsics calibration; print ArUco board; detection on live stream (**10/25**).
4. Mechanical: payload spec (mass, size), two release concepts sketched, servo ordered.
5. Repo scaffold per §5 with mock nodes publishing fake targets so control can start in sim.
