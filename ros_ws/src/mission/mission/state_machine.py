"""
Offboard precision-landing mission, without ROS.

The node (mission_node.py) turns PX4 messages into a VehicleState, calls
Mission.step() at a fixed rate, and turns the Output into PX4 setpoints and
commands. Keeping the logic here lets it run against a simulated drone in
tests.

The pilot arms the drone; the mission takes off takeoff_delay seconds after
it sees that happen, so the pilot can still cancel by disarming. It only
reacts to arming it saw happen (disarmed, then armed), so starting the node
next to a drone that's already armed never takes it over.

Given a pickup coordinate, the flight has two legs. The pickup leg flies to
the box on its GCP, lands on it, closes the claw, arms again by itself, and
checks from low overhead that the box came along. The delivery leg is the
landing on the red target, then the claw opens. Without one, there is only
the delivery leg.

After landing on the target, the claw opens (release_after_landing), then
the drone arms again by itself, climbs to cruise height, flies back to
where the pilot armed it, and lands there (return_after_landing).

Positions are PX4 local NED (m). Heights are measured up from where the
reference point sat when the drone last took off, by PX4's height. In
DESCEND, once the estimator has measured the ground at the target from the
center dot (or the box), they're measured up from where the reference point
will be when landed there.
"""

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Dict, List, Optional, Tuple

from mission.geo import project, reproject
import numpy as np

# Values from PX4's VehicleStatus and SensorGps messages
NAV_STATE_AUTO_RTL = 5
NAV_STATE_OFFBOARD = 14
NAV_STATE_AUTO_LAND = 18
GPS_FIX_RTK_FIXED = 6
# VehicleStatus.latest_disarming_reason when PX4 disarmed by itself after landing. Our
# firmware sends 6, though the px4_msgs on the Pi calls 6 SAFETY_BUTTON and 7
# AUTO_DISARM_LAND: its numbering doesn't match the firmware's. Every PX4 landing in the
# 12/5 bags reported 6; the pilot's disarm switch reported 2.
DISARM_REASON_AUTO_LAND = 6

# Gripper positions, as last confirmed by the gripper node
GRIPPER_OPEN = 'open'
GRIPPER_CLOSED = 'closed'


class State(Enum):
    PREFLIGHT = 'PREFLIGHT'    # Waiting for the pilot to arm
    ARMED = 'ARMED'            # Countdown after arming; disarming cancels
    TAKEOFF = 'TAKEOFF'        # Switch to offboard, climb
    TRANSIT = 'TRANSIT'        # Fly to the target coordinate
    ACQUIRE = 'ACQUIRE'        # Hover until the target estimate is valid
    ALIGN = 'ALIGN'            # Move over the estimate
    DESCEND = 'DESCEND'        # Descend while tracking the estimate
    FINAL = 'FINAL'            # Over the box: steer down slowly, then hand PX4 the last few cm
    HOLD = 'HOLD'              # Test-flight endings: hover, then land
    LAND = 'LAND'              # PX4 lands in place and disarms
    GRIP = 'GRIP'              # Landed on the box: close the claw
    REARM = 'REARM'            # Switch to offboard and arm again, on the box
    VERIFY = 'VERIFY'          # Hover low over the GCP: did the box come along?
    RELEASE = 'RELEASE'        # Landed on the target with the box: open the claw
    ABORT = 'ABORT'            # Climb back to cruise height, then retry or RTL
    RTL = 'RTL'                # PX4 returns to launch
    DONE = 'DONE'              # Finished: no more setpoints or commands
    OVERRIDDEN = 'OVERRIDDEN'  # Pilot or PX4 took over: hands off for good


class Command(Enum):
    OFFBOARD = 'offboard'
    LAND = 'land'
    RTL = 'rtl'
    ARM = 'arm'
    GRIP = 'grip'
    RELEASE = 'release'


# Where a test flight stops (PLAN.md testing ladder steps 5 to 8)
ENDINGS = ('transit', 'align', 'descend', 'land')
# Where the pickup leg stops: the same, then 'grip' (land on the box and close the claw)
# or 'deliver' (take the box to the target, where `end` applies)
PICKUP_ENDINGS = ENDINGS + ('grip', 'deliver')

_STREAMING_STATES = (
    State.TAKEOFF, State.TRANSIT, State.ACQUIRE, State.ALIGN, State.DESCEND, State.FINAL,
    State.HOLD, State.VERIFY, State.ABORT)

_PICKUP = 'pickup'
_DELIVER = 'deliver'
_RETURN = 'return'   # Back to the launch point after landing on the target
# Over the launch point, wait this long at most to settle within align_radius before landing (s)
_RETURN_SETTLE_TIME = 5.0
# When slowing toward a point, never slower than this, so the setpoint doesn't creep for ever
# over the last centimeters: sideways and downward (m/s)
_MIN_ALIGN_SPEED = 0.2
_MIN_DESCENT_SPEED = 0.1
# After this long in ALIGN (s), descend as soon as the drone is within align_radius, without
# waiting for it to stay there: in gusts it might never
_ALIGN_PATIENCE = 10.0
# Slowing toward the height where it waits over the box, aim this far below it (m): the
# wait starts once the drone is under that height, and it must get there
_HOLD_UNDERSHOOT = 0.1
# FINAL takes the drone to be resting on something if it hasn't come down this much (m)...
_FINAL_PROGRESS = 0.02
# ...in this long (s) at a pickup_final_speed of 0.2 m/s, and in proportion longer if slower
_FINAL_STALL_TIME = 1.0


@dataclass
class MissionConfig:
    cruise_height: float = 12.0        # Transit and search height (m)
    max_height: float = 15.0           # Setpoints never go higher (m)
    max_target_distance: float = 200.0  # Refuse to start if the target is farther (m)
    climb_speed: float = 1.5           # m/s
    transit_speed: float = 3.0         # m/s
    # Slow down approaching the coordinate at this rate (m/s^2), instead of flying at
    # transit_speed until there and braking hard. A hard stop tilts the camera far enough
    # to swing the target out of the detector's reach. 0: full speed until there.
    transit_decel: float = 1.0
    align_speed: float = 1.0           # m/s
    # Slow down approaching the point over the target at this rate (m/s^2), instead of
    # stopping the setpoint dead: the drone flew 0.5-0.75 m past it (12/6). 0: full speed.
    align_decel: float = 0.5
    # Only start descending once the drone has stayed within align_radius this long (s), so
    # it has stopped and isn't just passing through. 0: as soon as it's within the radius.
    align_settle_time: float = 1.0
    descent_speed: float = 1.0         # m/s above slow_below_height
    slow_descent_speed: float = 0.5    # m/s below slow_below_height
    slow_below_height: float = 4.0     # m
    land_height: float = 0.8           # Hand over to PX4's land mode below this (m)
    land_height_without_dot: float = 2.0  # Same, if the dot hasn't given the height (m)
    commit_height: float = 2.0         # Target lost below this: land instead of aborting (m)
    arrive_radius: float = 1.0         # Transit is done within this of the coordinate (m)
    align_radius: float = 0.3          # Aligned within this of the estimate (m)
    realign_radius: float = 1.0        # Pause the descent beyond this (m)
    acquire_timeout: float = 20.0      # s
    target_lost_timeout: float = 2.0   # No accepted detection for this long (s)
    # Same, below commit_height (s). Sightings reach the mission about 0.3-0.5 s after
    # their image is taken on the Pi, so this must leave room for that.
    commit_lost_timeout: float = 1.0
    # No TargetEstimate message for this long (s). The estimator node has paused for
    # about a second while its sightings kept coming (12/6), so ride that out.
    estimate_timeout: float = 2.0
    max_retries: int = 1
    require_rtk_fix: bool = True
    end: str = 'land'                  # One of ENDINGS
    hold_time: float = 10.0            # Hover time for the test endings (s)
    takeoff_delay: float = 5.0         # Countdown from arming to takeoff (s)
    warmup_time: float = 1.0           # Stream setpoints this long before offboard (s)
    command_interval: float = 1.0      # Resend an unanswered command after this (s)
    engage_timeout: float = 5.0        # Wait this long for PX4 to accept offboard (s)
    # After landing on the target (end 'land'): open the claw, then arm again, fly back to
    # where the pilot armed at cruise_height, and land there. Only after PX4 has landed and
    # disarmed by itself: a pilot disarm or kill leaves the claw and the drone alone.
    release_after_landing: bool = True
    return_after_landing: bool = True

    # Pickup leg, flown only when the mission is given a pickup coordinate
    pickup_end: str = 'deliver'        # One of PICKUP_ENDINGS
    pickup_height: float = 6.0         # Transit and search height over the box (m)
    pickup_test_height: float = 1.5    # Hover height for pickup_end 'descend' (m)
    # Hand over to PX4's land mode below this, by the box's size (m). The box must still be
    # in the camera's view here; see RUNNING.md for working it out.
    pickup_land_height: float = 0.4
    pickup_land_height_without_size: float = 1.5  # Same, if the box hasn't given the height
    # Slow the descent toward that height at this rate (m/s^2), so the drone arrives at about
    # 0.1 m/s instead of braking from slow_descent_speed, which sank it 0.2 m past (12/6).
    # 0: slow_descent_speed all the way.
    pickup_hold_decel: float = 0.1
    pickup_land_radius: float = 0.05   # Claw within this of the box before going on (m)
    # And it must stay there, square to the box, this long (s): it has stopped, and isn't
    # just passing through. 0: go on the moment it's there.
    pickup_settle_time: float = 1.0
    # Go on anyway after waiting this long at that height (s). PX4 takes 4-5 s to stop a
    # slide in the wind and come back (12/6).
    pickup_settle_timeout: float = 10.0
    # From pickup_land_height, keep steering in offboard and come down this slowly (m/s),
    # holding the box's last position once the camera loses it, instead of handing PX4's land
    # mode that stretch: it drifted 18 cm in the last 0.4 m (12/6). 0: hand over there.
    pickup_final_speed: float = 0.2
    # On that stretch, stop coming down while the claw is more than pickup_land_radius from
    # the box, until it's back within half of that, for this long in total (s); then go down
    # anyway. 0: never stop.
    pickup_final_wait: float = 20.0
    # Then hand over to PX4's land mode this high above the landed position (m): it touches
    # down and disarms by itself, which the claw waits for
    pickup_handover_height: float = 0.05
    # Landed farther than this from the box (m), by PX4's position, the claw can't have it:
    # don't close it; take off and try again instead (max_pickup_retries). 0: always close.
    pickup_grip_radius: float = 0.1
    # Claw's position from the reference point (PX4's, the IMU): forward, right (m). The
    # mission puts the claw, not the reference point, over the box and over the target.
    gripper_offset: Tuple[float, float] = (0.0, 0.0)
    # Which way the claw's jaws close, in degrees clockwise from the nose: 0 if they close
    # front to back, 90 if side to side. Over the box, the mission turns the drone so they
    # close across the box's short side. NaN: don't turn; keep the heading from arming.
    gripper_jaw_axis_deg: float = math.nan
    # Turn this fast (deg/s): well under the estimator's max_angular_rate_deg, above which it
    # drops sightings
    pickup_yaw_rate_deg: float = 15.0
    pickup_yaw_tolerance_deg: float = 5.0  # Jaws this square to the box before handing over
    gripper_timeout: float = 10.0      # Wait this long for the claw to open or close (s)
    verify_height: float = 2.0         # Look back down at the GCP from this height (m)
    verify_time: float = 3.0           # For this long (s)
    max_pickup_retries: int = 1

    def __post_init__(self):
        if self.end not in ENDINGS:
            raise ValueError(f"end must be one of {ENDINGS}, not '{self.end}'")
        if self.pickup_end not in PICKUP_ENDINGS:
            raise ValueError(
                f"pickup_end must be one of {PICKUP_ENDINGS}, not '{self.pickup_end}'")
        if len(self.gripper_offset) != 2:
            raise ValueError('gripper_offset must be [forward, right] in meters')


@dataclass
class TargetInfo:
    """The latest TargetEstimate, with times in ROS time (s)."""

    valid: bool
    north: float
    east: float
    last_detection: float  # Capture time of the latest accepted detection
    received: float        # When this estimate arrived
    # Reference point's Down when landed on the target, if the dot has given it
    landed_down: Optional[float] = None
    # Pickup box: its long side as a heading (rad), either way along it, once it's been seen
    box_yaw: Optional[float] = None


@dataclass
class PickupSighting:
    """The latest frame in which the pickup detector found the GCP or the box."""

    time: float  # Capture time (s)
    box: bool    # The box was there, not just the GCP


@dataclass
class VehicleState:
    time: float                         # ROS time (s)
    position: Optional[np.ndarray]      # NED, None while PX4's position isn't valid
    heading: float                      # rad
    armed: Optional[bool]               # None while PX4's status is unknown
    nav_state: int
    failsafe: bool = False
    ref_latlon: Optional[Tuple[float, float]] = None  # PX4's local origin
    gps_fix_type: int = 0
    target: Optional[TargetInfo] = None
    # Pickup only
    disarm_reason: Optional[int] = None  # VehicleStatus.latest_disarming_reason
    pickup_target: Optional[TargetInfo] = None
    pickup_sighting: Optional[PickupSighting] = None
    gripper: Optional[str] = None       # GRIPPER_OPEN, GRIPPER_CLOSED or None (unknown)


@dataclass
class Setpoint:
    position: np.ndarray  # NED (m)
    velocity: np.ndarray  # NED (m/s), feedforward
    yaw: float            # rad


@dataclass
class Output:
    setpoint: Optional[Setpoint] = None  # None: don't stream offboard setpoints
    commands: List[Command] = field(default_factory=list)


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def wrap_half_turn(angle: float) -> float:
    """Wrap an angle to [-pi/2, pi/2): for turns where half a turn more is just as good."""
    return (angle + math.pi / 2) % math.pi - math.pi / 2


def step_toward(current: np.ndarray, goal: np.ndarray, max_step: float) -> np.ndarray:
    """Move current toward goal by at most max_step."""
    delta = goal - current
    distance = float(np.linalg.norm(delta))
    if distance <= max_step:
        return goal.copy()
    return current + delta * (max_step / distance)


class Mission:
    """The mission from PLAN.md's state table, one step() per control tick."""

    def __init__(
        self, config: MissionConfig, target_lat: float, target_lon: float,
        pickup_lat: Optional[float] = None, pickup_lon: Optional[float] = None,
    ):
        self.config = config
        self.state = State.PREFLIGHT
        # Log lines for the node to print, oldest first. The node clears it.
        self.messages: List[str] = []
        self._target_latlon = (target_lat, target_lon)
        self._target_ne: Optional[np.ndarray] = None
        self._pickup_latlon = None if pickup_lat is None else (pickup_lat, pickup_lon)
        self._pickup_ne: Optional[np.ndarray] = None
        self._launch_latlon: Optional[Tuple[float, float]] = None  # Where the pilot armed
        self._launch_ne: Optional[np.ndarray] = None
        self._leg = _PICKUP if self.has_pickup else _DELIVER
        self._carrying = False      # The claw has closed on the box
        self._vehicle: Optional[VehicleState] = None
        self._time = 0.0
        self._dt = 0.0
        self._abort_requested = False
        self._seen_disarmed = False  # Only arming seen after a disarm starts the mission
        self._readiness: Optional[str] = None
        self._countdown: Optional[int] = None
        self._streaming_since = 0.0
        self._state_start = 0.0
        self._pad_down = 0.0
        self._yaw = 0.0
        self._setpoint = np.zeros(3)
        self._engaged = False       # PX4 has been in offboard and armed
        self._mode_reached = False  # PX4 has entered the mode we asked for (LAND, RTL)
        self._paused = False
        self._retries = 0
        self._pickup_retries = 0
        self._rearm_offboard_seen = False
        self._rearm_nav_state = 0
        self._go_around = False     # Taking off again to retry, after landing off the box
        self._aligned_since: Optional[float] = None       # Within align_radius since then
        self._settle_start: Optional[float] = None        # Waiting over the box since then
        self._settle_height = 0.0                         # The height that wait is at
        self._steady_since: Optional[float] = None        # Claw over the box since then
        self._final_box: Optional[np.ndarray] = None      # Box position held for FINAL
        self._final_landed_down = 0.0
        self._final_lowest = math.inf                     # Lowest height reached in FINAL
        self._final_progress_time = 0.0                   # When that last dropped
        self._final_waited = 0.0                          # FINAL's time stopped, off the box
        self._final_stopped = False                       # FINAL is stopped now
        self._verify_start: Optional[float] = None
        self._verify_counts = [0, 0]  # Frames since _verify_start: GCP or box, box
        self._last_sighting = -math.inf
        self._last_sent: Dict[Command, float] = {}

    # Operator requests

    def request_abort(self) -> Tuple[bool, str]:
        if self.state in (State.DONE, State.OVERRIDDEN, State.RTL):
            return False, f'Nothing to abort ({self.state.value})'
        self._abort_requested = True
        return True, 'Aborting'

    @property
    def leg(self) -> str:
        """
        Return which leg is being flown.

        'pickup' (to the box, through VERIFY), 'deliver' (to the target), or 'return' (back
        to the launch point).
        """
        return self._leg

    @property
    def has_pickup(self) -> bool:
        return self._pickup_latlon is not None

    @property
    def target_coordinate(self) -> Optional[np.ndarray]:
        """Return the target coordinate in local NED (north, east), once known."""
        return None if self._target_ne is None else self._target_ne.copy()

    # Control tick

    def step(self, vehicle: VehicleState) -> Output:
        self._dt = min(max(vehicle.time - self._time, 0.0), 0.2) if self._time else 0.0
        self._time = vehicle.time
        self._vehicle = vehicle

        if self._abort_requested:
            self._abort_requested = False
            self._handle_abort()
        self._check_takeover(vehicle)

        handler = {
            State.PREFLIGHT: self._preflight,
            State.ARMED: self._armed,
            State.TAKEOFF: self._takeoff,
            State.TRANSIT: self._transit,
            State.ACQUIRE: self._acquire,
            State.ALIGN: self._align,
            State.DESCEND: self._descend,
            State.FINAL: self._final,
            State.HOLD: self._hold_state,
            State.LAND: self._land,
            State.GRIP: self._grip,
            State.REARM: self._rearm,
            State.VERIFY: self._verify,
            State.RELEASE: self._release,
            State.ABORT: self._abort,
            State.RTL: self._rtl,
        }.get(self.state)
        return handler(vehicle) if handler else Output()

    # Checks that apply in every state

    def _handle_abort(self) -> None:
        if (self.state in (State.PREFLIGHT, State.ARMED)
                or (self.state == State.TAKEOFF and not self._engaged)):
            # Not flying yet: just stop. The pilot disarms.
            self._enter(State.DONE, 'operator abort before takeoff')
        elif (self.state in (State.GRIP, State.RELEASE)
                or (self.state == State.REARM and not self._engaged)):
            self._enter(State.DONE, 'operator abort on the ground; disarm if armed')
        elif self.state not in (State.RTL, State.DONE, State.OVERRIDDEN):
            self._enter(State.RTL, 'operator abort')

    def _check_takeover(self, v: VehicleState) -> None:
        """Stop for good if the pilot or PX4 has taken control."""
        if self.state in _STREAMING_STATES and self._engaged:
            problem = None
            if v.failsafe:
                problem = 'PX4 failsafe'
            elif v.nav_state != NAV_STATE_OFFBOARD:
                problem = f'left offboard mode (nav_state {v.nav_state})'
            elif not v.armed:
                problem = 'disarmed'
            elif v.position is None:
                problem = 'PX4 position not valid'
            if problem:
                self._enter(State.OVERRIDDEN, problem + '; no more setpoints or commands')
        elif self.state in (State.LAND, State.RTL) and self._mode_reached and v.armed:
            expected = NAV_STATE_AUTO_LAND if self.state == State.LAND else NAV_STATE_AUTO_RTL
            if v.nav_state != expected:
                self._enter(State.OVERRIDDEN, f'left {self.state.value} (nav_state {v.nav_state})')

    def _preflight_problem(self, v: Optional[VehicleState]) -> Optional[str]:
        if v is None:
            return 'No data from PX4 yet'
        if v.position is None:
            return 'PX4 local position not valid'
        if v.ref_latlon is None:
            return 'PX4 has no global reference for its local frame yet'
        if self.config.require_rtk_fix and v.gps_fix_type < GPS_FIX_RTK_FIXED:
            return f'No RTK fixed solution (GPS fix type {v.gps_fix_type})'
        if v.failsafe:
            return 'PX4 is in failsafe'
        coordinates = [('Target', self._target_latlon, 'target_lat and target_lon')]
        if self.has_pickup:
            coordinates.append(('Pickup', self._pickup_latlon, 'pickup_lat and pickup_lon'))
        for name, latlon, params in coordinates:
            point = np.array(project(*latlon, *v.ref_latlon))
            distance = float(np.linalg.norm(point - v.position[:2]))
            if distance > self.config.max_target_distance:
                return f'{name} coordinate is {distance:.0f} m away; check {params}'
        return None

    # States

    def _preflight(self, v: VehicleState) -> Output:
        """Wait for the pilot to arm, then start if everything is ready."""
        problem = self._preflight_problem(v)
        if v.armed is None:
            # Unknown is not disarmed: otherwise a drone that was armed before the
            # node started would look freshly armed once its status arrives
            self._show_readiness('Not ready: no vehicle status from PX4')
            return Output()
        if not v.armed:
            self._seen_disarmed = True
            self._show_readiness(
                'Not ready: ' + problem if problem else 'Ready: arm to start the mission')
            return Output()
        if not self._seen_disarmed:
            return Output()  # Armed since before we started watching: not our cue

        # The pilot just armed
        self._seen_disarmed = False
        self._readiness = None
        if problem:
            self._log(f'Armed, but not starting: {problem}. Disarm, fix it, and arm again')
            return Output()
        self._target_ne = np.array(project(*self._target_latlon, *v.ref_latlon))
        self._pad_down = float(v.position[2])
        self._yaw = v.heading
        self._setpoint = v.position.copy()
        # Kept as latitude and longitude, like the coordinates, and turned into local
        # coordinates when it's needed
        self._launch_latlon = reproject(float(v.position[0]), float(v.position[1]), *v.ref_latlon)
        self._log(f'Target coordinate at local ({self._target_ne[0]:.1f}, '
                  f'{self._target_ne[1]:.1f}) m')
        if self.has_pickup:
            self._pickup_ne = np.array(project(*self._pickup_latlon, *v.ref_latlon))
            self._log(f'Pickup coordinate at local ({self._pickup_ne[0]:.1f}, '
                      f'{self._pickup_ne[1]:.1f}) m')
        self._countdown = None
        self._streaming_since = v.time
        self._enter(State.ARMED, f'taking off in {self.config.takeoff_delay:g} s; '
                    'disarm to cancel')
        return self._armed(v)

    def _armed(self, v: VehicleState) -> Output:
        """
        Count down before taking off, so the pilot can still cancel by disarming.

        Setpoints already stream during the countdown. PX4 ignores them until
        it's in offboard, but needs them streaming before it will switch.
        """
        if not v.armed:
            self._enter(State.PREFLIGHT, 'disarmed during the countdown; waiting for arming')
            return Output()
        problem = self._preflight_problem(v)
        if problem:
            self._enter(State.PREFLIGHT, f'{problem}. Disarm, fix it, and arm again')
            return Output()
        remaining = self.config.takeoff_delay - (v.time - self._state_start)
        if remaining <= 0.0:
            self._enter(State.TAKEOFF)
            return self._takeoff(v)
        seconds = math.ceil(remaining)
        if seconds != self._countdown:
            self._countdown = seconds
            self._log(f'Taking off in {seconds} s')
        return self._hold()

    def _takeoff(self, v: VehicleState) -> Output:
        if not self._engaged:
            if not v.armed:
                self._enter(State.PREFLIGHT, 'disarmed before takeoff; waiting for arming')
                return Output()
            output = self._hold()
            if v.nav_state == NAV_STATE_OFFBOARD:
                self._engaged = True
                self._log('In offboard: climbing')
            elif v.time - self._state_start > self.config.engage_timeout:
                self._enter(State.PREFLIGHT, 'PX4 did not switch to offboard. Disarm and arm '
                            'again to retry')
                return Output()
            elif v.time - self._streaming_since >= self.config.warmup_time:
                # PX4 only accepts offboard after setpoints have been streaming a while
                self._send(output, Command.OFFBOARD)
            return output
        cruise_height = self._cruise_height()
        output = self._move(goal_height=cruise_height, speed_z=self.config.climb_speed)
        self._open_claw_for_pickup(output, v)
        if self._height(v) >= cruise_height - 0.3:
            if self._go_around:
                # It took off from beside the box: look from here, not from its coordinate
                self._go_around = False
                self._enter(State.ACQUIRE, 'over the box again')
            else:
                self._enter(State.TRANSIT)
        return output

    def _transit(self, v: VehicleState) -> Output:
        cfg = self.config
        coordinate = self._leg_coordinate()
        speed = cfg.transit_speed
        if cfg.transit_decel > 0.0:
            # Fast enough to stop at the coordinate at transit_decel, and no slower than a
            # crawl, so the setpoint doesn't creep for ever over the last centimeters
            remaining = float(np.linalg.norm(coordinate - self._setpoint[:2]))
            speed = min(speed, max(math.sqrt(2.0 * cfg.transit_decel * remaining), 0.3))
        output = self._move(
            goal_xy=coordinate, speed_xy=speed,
            goal_height=self._cruise_height(), speed_z=cfg.climb_speed)
        self._open_claw_for_pickup(output, v)
        # The setpoint must have got there too, or HOLD and ACQUIRE would hold short of the
        # coordinate while it's still slowing down
        setpoint_there = np.array_equal(self._setpoint[:2], coordinate)
        error = float(np.linalg.norm(v.position[:2] - coordinate))
        if setpoint_there and error < cfg.arrive_radius:
            if self._leg != _RETURN:
                self._enter(State.HOLD if self._end() == 'transit' else State.ACQUIRE)
                return output
            # PX4 lands wherever the drone is when it switches, so settle over the point first
            if self._settle_start is None:
                self._settle_start = v.time
            if error < cfg.align_radius or v.time - self._settle_start > _RETURN_SETTLE_TIME:
                self._enter(State.LAND, f'{error:.2f} m from the launch point')
        return output

    def _acquire(self, v: VehicleState) -> Output:
        if self._target_seen(v) is not None:
            self._enter(State.ALIGN)
            return self._align(v)
        if v.time - self._state_start > self.config.acquire_timeout:
            self._enter(State.ABORT, 'target not found')
            return self._abort(v)
        output = self._hold()
        self._open_claw_for_pickup(output, v)
        return output

    def _align(self, v: VehicleState) -> Output:
        target = self._target_seen(v)
        if target is None:
            self._enter(State.ABORT, 'target lost')
            return self._abort(v)
        cfg = self.config
        aim = self._aim(target)
        speed = cfg.align_speed
        if cfg.align_decel > 0.0:
            # Slow enough to stop over the target at align_decel, as in TRANSIT
            remaining = float(np.linalg.norm(aim - self._setpoint[:2]))
            speed = min(
                speed, max(math.sqrt(2.0 * cfg.align_decel * remaining), _MIN_ALIGN_SPEED))
        output = self._move(goal_xy=aim, speed_xy=speed)
        claw_open = self._open_claw_for_pickup(output, v)
        # Over the target and stopped there, not flying through: it has stayed a while
        if np.linalg.norm(v.position[:2] - aim) >= cfg.align_radius:
            self._aligned_since = None
        elif self._aligned_since is None:
            self._aligned_since = v.time
        settle_time = cfg.align_settle_time
        if v.time - self._state_start > _ALIGN_PATIENCE:
            settle_time = 0.0
        if self._aligned_since is not None and v.time - self._aligned_since >= settle_time:
            if self._end() == 'align':
                self._enter(State.HOLD)
            elif claw_open:
                self._enter(State.DESCEND)
            elif v.time - self._state_start > self.config.gripper_timeout:
                self._enter(State.ABORT, 'the claw did not open')
                return self._abort(v)
        return output

    def _descend(self, v: VehicleState) -> Output:
        cfg = self.config
        end = self._end()
        pickup = self._leg == _PICKUP
        hold_height = cfg.pickup_test_height if pickup else cfg.slow_below_height
        estimate = self._leg_estimate(v)
        height = self._height(v)
        if pickup:
            land_height = cfg.pickup_land_height_without_size
            if estimate is not None and estimate.landed_down is not None:
                height = estimate.landed_down - float(v.position[2])
                land_height = cfg.pickup_land_height
        else:
            land_height = cfg.land_height_without_dot
            if estimate is not None and estimate.landed_down is not None:
                height, land_height = estimate.landed_down - float(v.position[2]), cfg.land_height

        # Waiting over the box already? Then it still is if it bobs back above that height.
        # The wait starts over when the box's size first gives the height: that moves it from
        # pickup_land_height_without_size down to pickup_land_height.
        waiting = self._settle_start is not None and self._settle_height == land_height
        # With the box's height, the mission steers the rest of the way down (FINAL); without
        # it, the height isn't known well enough to come that low, so PX4 lands from here
        steers_down = (pickup and land_height == cfg.pickup_land_height
                       and cfg.pickup_final_speed > 0.0)

        committed = end == 'land' and height < cfg.commit_height
        target = self._target_seen(
            v, cfg.commit_lost_timeout if committed else cfg.target_lost_timeout)
        if target is None:
            if committed:
                # Waiting over the box, a slide can take it out of view (12/6, 14:49). It
                # hasn't moved: FINAL steers down on its last position, where PX4's land mode
                # would land wherever the drone has slid to.
                box = None if estimate is None else np.array([estimate.north, estimate.east])
                if waiting and steers_down and box is not None and np.all(np.isfinite(box)):
                    self._start_final(v, box, estimate.landed_down, height, 'lost sight of the '
                                      f'box at {height:.2f} m: steering down on where it was')
                    return self._final(v)
                self._enter(State.LAND, f'target lost at {height:.1f} m')
                return self._land(v)
            self._enter(State.ABORT, 'target lost')
            return self._abort(v)

        if pickup:
            self._turn_to_box(v)
        aim = self._aim(target)
        error = float(np.linalg.norm(v.position[:2] - aim))
        if self._paused and error < cfg.align_radius:
            self._paused = False
            self._log('Back over the target: descending')
        elif not self._paused and error > cfg.realign_radius:
            self._paused = True
            self._log(f'{error:.1f} m off the target: holding height to re-align')

        # Over the box, only go on down once the claw is right above it, and square to it if
        # the mission turns it, and has stayed so for a while: stopped, not passing through
        settling = False
        at_hold = pickup and end == 'land' and (height < land_height or waiting)
        if at_hold:
            if not waiting:
                self._settle_start = v.time
                self._settle_height = land_height
                self._steady_since = None
            waited = v.time - self._settle_start
            twist = self._box_yaw_error(v.heading, v)
            twisted = twist is not None and abs(twist) > math.radians(cfg.pickup_yaw_tolerance_deg)
            off = error > cfg.pickup_land_radius or twisted
            if off:
                self._steady_since = None
            elif self._steady_since is None:
                self._steady_since = v.time
            steady = (self._steady_since is not None
                      and v.time - self._steady_since >= cfg.pickup_settle_time)
            settling = not steady and waited < cfg.pickup_settle_timeout
            if off and not settling:
                turned = '' if twist is None else f' and {abs(math.degrees(twist)):.0f} deg'
                self._log(f'Still {error:.2f} m{turned} off the box after {waited:.0f} s: '
                          'going down anyway')

        # Coming down to wait over the box, slow down on the way instead of braking there
        easing = pickup and end == 'land' and cfg.pickup_hold_decel > 0.0
        goal_height = None
        if settling:
            goal_height = land_height + self._height(v) - height  # Wait here
        # Don't let the height setpoint run more than 1 m ahead of the drone
        elif not self._paused and self._setpoint[2] - v.position[2] < 1.0:
            goal_height = land_height - (_HOLD_UNDERSHOOT if easing else 0.5)
            if end == 'descend':
                goal_height = hold_height
            goal_height += self._height(v) - height  # _move measures from the pad
        speed_z = cfg.descent_speed if height > cfg.slow_below_height else cfg.slow_descent_speed
        if easing:
            above = max(height - land_height, 0.0)
            speed_z = min(speed_z, max(
                math.sqrt(2.0 * cfg.pickup_hold_decel * above), _MIN_DESCENT_SPEED))
        output = self._move(
            goal_xy=aim, speed_xy=cfg.align_speed, goal_height=goal_height, speed_z=speed_z)

        if end == 'descend' and height <= hold_height + 0.2:
            self._enter(State.HOLD)
        elif end == 'land' and (at_hold if pickup else height < land_height) and not settling:
            if steers_down:
                self._start_final(v, target, estimate.landed_down, height,
                                  f'claw over the box at {height:.2f} m')
            else:
                self._enter(State.LAND)
        return output

    def _start_final(
        self, v: VehicleState, box: np.ndarray, landed_down: float, height: float, reason: str
    ) -> None:
        """Go on to FINAL, holding the box's position (north, east) from here on."""
        self._final_box = box.copy()
        self._final_landed_down = landed_down
        self._final_lowest = height
        self._final_progress_time = v.time
        self._final_waited = 0.0
        self._final_stopped = False
        self._enter(State.FINAL, reason)

    def _final(self, v: VehicleState) -> Output:
        """
        Come down slowly over the box in offboard, then hand PX4 the last few centimeters.

        The camera loses the box on the way (see RUNNING.md, pickup_land_height), so the box's
        position from the start of FINAL is held: a lost target is expected here, not a reason
        to stop. Hands over at pickup_handover_height above the landed position, or as soon as
        the drone stops coming down (it's already resting on something).

        It only comes down while the claw is over the box. If the drone slides off, as the
        wind made it below half a meter (12/6), it stops coming down until PX4 has brought it
        back, for pickup_final_wait in total; after that it goes down anyway.
        """
        cfg = self.config
        height = self._final_landed_down - float(v.position[2])
        if height < self._final_lowest - _FINAL_PROGRESS:
            self._final_lowest = height
            self._final_progress_time = v.time
        if height <= cfg.pickup_handover_height:
            self._enter(State.LAND, f'{height:.2f} m above the landing')
            return self._land(v)

        self._turn_to_box(v)
        aim = self._aim(self._final_box)
        error = float(np.linalg.norm(v.position[:2] - aim))
        # Once stopped, wait until it's well back inside before going on: otherwise it would
        # come down the whole way at the edge of the radius
        radius = cfg.pickup_land_radius * (0.5 if self._final_stopped else 1.0)
        if error > radius and self._final_waited < cfg.pickup_final_wait:
            if not self._final_stopped:
                # Stop where the drone is: the setpoint runs a little ahead of it, below
                self._final_stopped = True
                self._setpoint[2] = min(self._setpoint[2], float(v.position[2]))
            self._final_waited += self._dt
            self._final_progress_time = v.time  # Stopped on purpose, not resting on something
            if self._final_waited >= cfg.pickup_final_wait:
                self._log(f'Still {error:.2f} m off the box after stopping for '
                          f'{cfg.pickup_final_wait:g} s on the way down: going down anyway')
            return self._move(goal_xy=aim, speed_xy=cfg.align_speed)
        self._final_stopped = False

        # A slower descent takes longer to show: the same margin at any speed
        stall_time = _FINAL_STALL_TIME * max(1.0, 0.2 / cfg.pickup_final_speed)
        if v.time - self._final_progress_time > stall_time:
            self._enter(State.LAND, f'stopped coming down at {height:.2f} m')
            return self._land(v)
        # Aim below the handover height, so the setpoint keeps coming down at the final speed
        goal_height = cfg.pickup_handover_height - 0.2 + self._height(v) - height
        return self._move(
            goal_xy=aim, speed_xy=cfg.align_speed,
            goal_height=goal_height, speed_z=cfg.pickup_final_speed)

    def _hold_state(self, v: VehicleState) -> Output:
        if v.time - self._state_start > self.config.hold_time:
            self._enter(State.LAND, 'test hold finished')
            return self._land(v)
        target = self._target_seen(v) if self._end() != 'transit' else None
        if target is not None:
            if self._leg == _PICKUP:
                self._turn_to_box(v)
            return self._move(goal_xy=self._aim(target), speed_xy=self.config.align_speed)
        return self._hold()

    def _abort(self, v: VehicleState) -> Output:
        cruise_height = self._cruise_height()
        output = self._move(goal_height=cruise_height, speed_z=self.config.climb_speed)
        if self._height(v) >= cruise_height - 0.3:
            if self._retries < self.config.max_retries:
                self._retries += 1
                self._enter(State.ACQUIRE, f'retry {self._retries} of {self.config.max_retries}')
            else:
                self._enter(State.RTL, 'out of retries')
        return output

    def _land(self, v: VehicleState) -> Output:
        cfg = self.config
        acts_after = self.has_pickup or cfg.release_after_landing or cfg.return_after_landing
        if acts_after and v.armed is None:
            # Status unknown: be sure it has landed before using the claw or arming again
            return Output()
        if not v.armed:
            return self._landed(v)
        return self._hand_over(v, NAV_STATE_AUTO_LAND, Command.LAND)

    def _landed(self, v: VehicleState) -> Output:
        """PX4 has landed and disarmed: pick up or put down the box, fly back, or finish."""
        cfg = self.config
        grip = self._leg == _PICKUP and cfg.pickup_end in ('grip', 'deliver')
        on_target = self._leg == _DELIVER and cfg.end == 'land'
        release = on_target and (self._carrying or cfg.release_after_landing)
        fly_back = on_target and cfg.return_after_landing
        if (grip or release or fly_back) and v.disarm_reason != DISARM_REASON_AUTO_LAND:
            # The pilot disarmed or killed it, or PX4 did for another reason: never use
            # the claw or arm again after that
            self._enter(State.DONE, 'disarmed, but not by PX4 after landing (reason '
                        f'{v.disarm_reason}): leaving the claw and the drone alone')
            return Output()
        # PX4's mode now (land): arming again stops if the pilot switches away from it
        self._rearm_nav_state = v.nav_state
        if grip:
            miss = self._claw_miss(v)
            if miss is not None and 0.0 < cfg.pickup_grip_radius < miss:
                return self._missed_box(v, miss)
            self._enter(State.GRIP, 'landed on the box and disarmed')
            return self._grip(v)
        if release:
            self._enter(State.RELEASE, 'landed on the target and disarmed')
            return self._release(v)
        if fly_back:
            return self._start_return(v, 'landed on the target and disarmed')
        if self._leg == _RETURN:
            self._enter(State.DONE, 'landed back at the launch point and disarmed')
        else:
            self._enter(State.DONE, 'landed and disarmed')
        return Output()

    def _grip(self, v: VehicleState) -> Output:
        if v.armed is not False:
            self._enter(State.OVERRIDDEN, 'armed (or status lost) while closing the claw')
            return Output()
        if v.gripper == GRIPPER_CLOSED:
            self._carrying = True
            if self.config.pickup_end == 'grip':
                self._enter(State.DONE, 'claw closed on the box')
            else:
                self._start_rearm(v, 'claw closed; taking off with the box')
            return Output()
        if v.time - self._state_start > self.config.gripper_timeout:
            self._enter(State.DONE, 'the claw did not close; check the gripper')
            return Output()
        output = Output()
        self._send(output, Command.GRIP)
        return output

    def _claw_miss(self, v: VehicleState) -> Optional[float]:
        """
        Return how far the claw has landed from the box (m), by PX4's position.

        The box is where FINAL held it; if PX4 landed from higher up, where the estimate has
        it. None if either position is unknown.
        """
        box = self._final_box
        if box is None and v.pickup_target is not None:
            box = np.array([v.pickup_target.north, v.pickup_target.east])
        if box is None or v.position is None or not np.all(np.isfinite(box)):
            return None
        # The drone's real heading, not the setpoint's: touching down turns it a few degrees
        claw = v.position[:2] + self._claw_offset(v.heading)
        return float(np.linalg.norm(claw - box))

    def _missed_box(self, v: VehicleState, miss: float) -> Output:
        """Landed too far from the box for the claw to have it: take off and try again."""
        cfg = self.config
        if cfg.pickup_end == 'deliver' and self._pickup_retries < cfg.max_pickup_retries:
            self._pickup_retries += 1
            self._go_around = True
            self._retries = 0
            self._start_rearm(
                v, f'landed {miss:.2f} m from the box, too far to grip it: taking off to try '
                f'again (retry {self._pickup_retries} of {cfg.max_pickup_retries})')
        else:
            retries = ', out of retries' if cfg.pickup_end == 'deliver' else ''
            self._enter(State.DONE, f'landed {miss:.2f} m from the box, too far to grip '
                        f'it{retries}: leaving the claw open and the drone on the ground')
        return Output()

    def _start_rearm(self, v: VehicleState, reason: str) -> None:
        """Take off again from where the drone sits, measuring heights from there."""
        self._engaged = False
        self._rearm_offboard_seen = False
        self._final_box = None
        self._pad_down = float(v.position[2])
        self._setpoint = v.position.copy()
        self._streaming_since = v.time
        self._enter(State.REARM, reason)

    def _start_return(self, v: VehicleState, reason: str) -> Output:
        """Arm again where the drone sits, to fly back to where the pilot armed."""
        if v.position is None or v.ref_latlon is None:
            self._enter(State.DONE, f'{reason}; not flying back: PX4 has no position')
            return Output()
        self._launch_ne = np.array(project(*self._launch_latlon, *v.ref_latlon))
        distance = float(np.linalg.norm(self._launch_ne - v.position[:2]))
        self._leg = _RETURN
        self._retries = 0
        self._start_rearm(v, f'{reason}; arming again to fly back to the launch point, '
                          f'{distance:.0f} m away')
        return Output()

    def _rearm(self, v: VehicleState) -> Output:
        """Stream setpoints, switch to offboard, then arm: the drone arms itself."""
        output = self._hold()
        if v.armed and v.nav_state == NAV_STATE_OFFBOARD:
            self._engaged = True
            self._log('Armed in offboard: climbing')
            if self._leg == _RETURN:
                self._enter(State.TAKEOFF, 'climbing to fly back to the launch point')
                return self._takeoff(v)
            if self._go_around:
                self._enter(State.TAKEOFF, 'climbing to come down on the box again')
                return self._takeoff(v)
            self._enter(State.VERIFY)
            return self._verify(v)
        # Never fight the pilot or PX4 for the drone
        problem = None
        if v.failsafe:
            problem = 'PX4 failsafe'
        elif v.armed:
            problem = f'armed outside offboard (nav_state {v.nav_state})'
        elif v.nav_state == NAV_STATE_OFFBOARD:
            self._rearm_offboard_seen = True
        elif self._rearm_offboard_seen or v.nav_state != self._rearm_nav_state:
            problem = f'switched to another mode (nav_state {v.nav_state})'
        if problem:
            self._enter(State.OVERRIDDEN, f'{problem} while arming again; '
                        'no more setpoints or commands')
            return Output()
        if v.time - self._state_start > 2.0 * self.config.engage_timeout:
            where = 'box' if self._leg == _PICKUP else 'target'
            self._enter(
                State.DONE, f'PX4 would not switch to offboard and arm; still on the {where}')
            return Output()
        if v.time - self._streaming_since >= self.config.warmup_time:
            self._send(output, Command.ARM if v.nav_state == NAV_STATE_OFFBOARD
                       else Command.OFFBOARD)
        return output

    def _verify(self, v: VehicleState) -> Output:
        """Climb a little over the GCP and see whether the box is still on it."""
        cfg = self.config
        output = self._move(goal_height=cfg.verify_height, speed_z=cfg.climb_speed)
        if self._height(v) < cfg.verify_height - 0.3:
            self._verify_start = None
            return output
        if self._verify_start is None:
            self._verify_start = v.time
            self._verify_counts = [0, 0]
        sighting = v.pickup_sighting
        if (sighting is not None and sighting.time > self._last_sighting
                and sighting.time >= self._verify_start):
            self._last_sighting = sighting.time
            self._verify_counts[0] += 1
            self._verify_counts[1] += sighting.box
        if v.time - self._verify_start < cfg.verify_time:
            return output

        seen, box = self._verify_counts
        if seen >= 5 and box >= 0.5 * seen:
            if self._pickup_retries < cfg.max_pickup_retries:
                self._pickup_retries += 1
                self._carrying = False
                self._enter(State.ALIGN, f'the box is still on the GCP ({box} of {seen} '
                            f'frames): retry {self._pickup_retries} of {cfg.max_pickup_retries}')
                return output
            self._log(f'The box is still on the GCP ({box} of {seen} frames), out of retries: '
                      'going on to the target anyway')
        elif seen < 5:
            self._log(f'Saw the GCP in only {seen} frames: could not check for the box; '
                      'going on to the target')
        else:
            self._log(f'Box picked up: the GCP is empty in {seen - box} of {seen} frames')
        self._leg = _DELIVER
        self._retries = 0
        self._enter(State.TAKEOFF, 'climbing to fly to the target')
        return output

    def _release(self, v: VehicleState) -> Output:
        if v.armed is not False:
            self._enter(State.OVERRIDDEN, 'armed (or status lost) while opening the claw')
            return Output()
        if v.gripper == GRIPPER_OPEN:
            reason = 'box released' if self._carrying else 'claw open'
            self._carrying = False
            return self._released(v, reason)
        if v.time - self._state_start > self.config.gripper_timeout:
            return self._released(v, 'the claw did not open; check the gripper')
        output = Output()
        self._send(output, Command.RELEASE)
        return output

    def _released(self, v: VehicleState, reason: str) -> Output:
        """After opening the claw (or giving up on it): fly back, or finish."""
        if self.config.return_after_landing:
            return self._start_return(v, reason)
        self._enter(State.DONE, reason)
        return Output()

    def _rtl(self, v: VehicleState) -> Output:
        return self._hand_over(v, NAV_STATE_AUTO_RTL, Command.RTL)

    def _hand_over(self, v: VehicleState, nav_state: int, command: Command) -> Output:
        """Ask PX4 for an auto mode, then wait for it to land and disarm."""
        if not v.armed:
            self._enter(State.DONE, 'landed and disarmed')
            return Output()
        if v.nav_state == nav_state:
            self._mode_reached = True
        if self._mode_reached:
            return Output()
        # Keep streaming until PX4 switches, so it never sees offboard setpoints stop
        output = self._hold()
        self._send(output, command)
        return output

    # Helpers

    def _enter(self, state: State, reason: str = '') -> None:
        self._log(f'{self.state.value} -> {state.value}' + (f': {reason}' if reason else ''))
        self.state = state
        self._state_start = self._time
        self._mode_reached = False
        self._paused = False
        self._aligned_since = None
        self._settle_start = None
        self._steady_since = None
        self._verify_start = None
        self._last_sent.clear()

    def _log(self, message: str) -> None:
        self.messages.append(message)

    def _show_readiness(self, readiness: str) -> None:
        """Log the readiness line when it changes, not on every tick."""
        if readiness != self._readiness:
            self._readiness = readiness
            self._log(readiness)

    def _height(self, v: VehicleState) -> float:
        return self._pad_down - float(v.position[2])

    # Per leg

    def _leg_coordinate(self) -> np.ndarray:
        if self._leg == _RETURN:
            return self._launch_ne
        return self._pickup_ne if self._leg == _PICKUP else self._target_ne

    def _leg_estimate(self, v: VehicleState) -> Optional[TargetInfo]:
        if self._leg == _RETURN:
            return None  # Nothing to look for on the way back
        return v.pickup_target if self._leg == _PICKUP else v.target

    def _cruise_height(self) -> float:
        return self.config.pickup_height if self._leg == _PICKUP else self.config.cruise_height

    def _end(self) -> str:
        """Where this leg's flight stops, as one of ENDINGS."""
        if self._leg == _DELIVER:
            return self.config.end
        return 'land' if self.config.pickup_end in ('grip', 'deliver') else self.config.pickup_end

    def _claw_offset(self, yaw: float) -> np.ndarray:
        """Return the claw's position from the reference point (north, east) at a heading."""
        forward, right = self.config.gripper_offset
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([forward * c - right * s, forward * s + right * c])

    def _aim(self, target: np.ndarray) -> np.ndarray:
        """
        Where the reference point goes to put the claw over target (north, east).

        On every flight, with a pickup or without: the claw lands on the bullseye's center too.
        """
        return target - self._claw_offset(self._yaw)

    def _box_yaw_error(self, heading: float, v: VehicleState) -> Optional[float]:
        """
        Return how far to turn from heading to put the jaws square to the box (rad).

        The jaws should close across the box's short side, so along the long side turned a
        quarter turn. Either way across is fine: the result is the shorter of the two turns.
        None if the mission doesn't turn to the box or doesn't know which way it points.
        """
        jaw_axis = self.config.gripper_jaw_axis_deg
        box = v.pickup_target
        if math.isnan(jaw_axis) or box is None or box.box_yaw is None:
            return None
        want = box.box_yaw + math.pi / 2 - math.radians(jaw_axis)
        return wrap_half_turn(want - heading)

    def _turn_to_box(self, v: VehicleState) -> None:
        """Turn the yaw setpoint toward putting the jaws square to the box, at a steady rate."""
        error = self._box_yaw_error(self._yaw, v)
        if error is None:
            return
        max_step = math.radians(self.config.pickup_yaw_rate_deg) * self._dt
        self._yaw = wrap_angle(self._yaw + max(-max_step, min(max_step, error)))

    def _open_claw_for_pickup(self, output: Output, v: VehicleState) -> bool:
        """On the way to the box, open the claw. Return whether it's ready to land on it."""
        if self._leg != _PICKUP or self.config.pickup_end not in ('grip', 'deliver'):
            return True
        if v.gripper == GRIPPER_OPEN:
            return True
        self._send(output, Command.RELEASE)
        return False

    def _target_seen(
        self, v: VehicleState, lost_timeout: Optional[float] = None
    ) -> Optional[np.ndarray]:
        """Return the estimate's (north, east) if it's valid and the target is in view."""
        if lost_timeout is None:
            lost_timeout = self.config.target_lost_timeout
        t = self._leg_estimate(v)
        if t is None or not t.valid:
            return None
        if v.time - t.received > self.config.estimate_timeout:
            return None
        if v.time - t.last_detection > lost_timeout:
            return None
        return np.array([t.north, t.east])

    def _send(self, output: Output, command: Command) -> None:
        """Add a command, at most once per command_interval."""
        if self._time - self._last_sent.get(command, -1e9) >= self.config.command_interval:
            output.commands.append(command)
            self._last_sent[command] = self._time

    def _hold(self) -> Output:
        return Output(setpoint=Setpoint(self._setpoint.copy(), np.zeros(3), self._yaw))

    def _move(self, goal_xy=None, speed_xy=0.0, goal_height=None, speed_z=0.0) -> Output:
        """Move the setpoint toward the goals at the given speeds, then stream it."""
        dt = self._dt
        new = self._setpoint.copy()
        if goal_xy is not None:
            new[:2] = step_toward(new[:2], np.asarray(goal_xy, dtype=float), speed_xy * dt)
        if goal_height is not None:
            goal_down = self._pad_down - min(goal_height, self.config.max_height)
            new[2] = step_toward(new[2:], np.array([goal_down]), speed_z * dt)[0]
        new[2] = max(new[2], self._pad_down - self.config.max_height)
        velocity = (new - self._setpoint) / dt if dt > 0 else np.zeros(3)
        self._setpoint = new
        return Output(setpoint=Setpoint(new.copy(), velocity, self._yaw))
