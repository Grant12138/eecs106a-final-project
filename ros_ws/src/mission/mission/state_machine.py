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

Positions are PX4 local NED (m). Heights are measured up from where the
reference point sat on the pad when the mission started, by PX4's height. In
DESCEND, once the estimator has measured the ground at the target from the
center dot, they're measured up from where the reference point will be when
landed there.
"""

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Dict, List, Optional, Tuple

from mission.geo import project
import numpy as np

# Values from PX4's VehicleStatus and SensorGps messages
NAV_STATE_AUTO_RTL = 5
NAV_STATE_OFFBOARD = 14
NAV_STATE_AUTO_LAND = 18
GPS_FIX_RTK_FIXED = 6


class State(Enum):
    PREFLIGHT = 'PREFLIGHT'    # Waiting for the pilot to arm
    ARMED = 'ARMED'            # Countdown after arming; disarming cancels
    TAKEOFF = 'TAKEOFF'        # Switch to offboard, climb
    TRANSIT = 'TRANSIT'        # Fly to the target coordinate
    ACQUIRE = 'ACQUIRE'        # Hover until the target estimate is valid
    ALIGN = 'ALIGN'            # Move over the estimate
    DESCEND = 'DESCEND'        # Descend while tracking the estimate
    HOLD = 'HOLD'              # Test-flight endings: hover, then land
    LAND = 'LAND'              # PX4 lands in place and disarms
    ABORT = 'ABORT'            # Climb back to cruise height, then retry or RTL
    RTL = 'RTL'                # PX4 returns to launch
    DONE = 'DONE'              # Finished: no more setpoints or commands
    OVERRIDDEN = 'OVERRIDDEN'  # Pilot or PX4 took over: hands off for good


class Command(Enum):
    OFFBOARD = 'offboard'
    LAND = 'land'
    RTL = 'rtl'


# Where a test flight stops (PLAN.md testing ladder steps 5 to 8)
ENDINGS = ('transit', 'align', 'descend', 'land')

_STREAMING_STATES = (
    State.TAKEOFF, State.TRANSIT, State.ACQUIRE, State.ALIGN, State.DESCEND, State.HOLD,
    State.ABORT)


@dataclass
class MissionConfig:
    cruise_height: float = 12.0        # Transit and search height (m)
    max_height: float = 15.0           # Setpoints never go higher (m)
    max_target_distance: float = 200.0  # Refuse to start if the target is farther (m)
    climb_speed: float = 1.5           # m/s
    transit_speed: float = 3.0         # m/s
    align_speed: float = 1.0           # m/s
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
    commit_lost_timeout: float = 0.5   # Same, below commit_height (s)
    estimate_timeout: float = 1.0      # No TargetEstimate message for this long (s)
    max_retries: int = 1
    require_rtk_fix: bool = True
    end: str = 'land'                  # One of ENDINGS
    hold_time: float = 10.0            # Hover time for the test endings (s)
    takeoff_delay: float = 5.0         # Countdown from arming to takeoff (s)
    warmup_time: float = 1.0           # Stream setpoints this long before offboard (s)
    command_interval: float = 1.0      # Resend an unanswered command after this (s)
    engage_timeout: float = 5.0        # Wait this long for PX4 to accept offboard (s)

    def __post_init__(self):
        if self.end not in ENDINGS:
            raise ValueError(f"end must be one of {ENDINGS}, not '{self.end}'")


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


@dataclass
class Setpoint:
    position: np.ndarray  # NED (m)
    velocity: np.ndarray  # NED (m/s), feedforward
    yaw: float            # rad


@dataclass
class Output:
    setpoint: Optional[Setpoint] = None  # None: don't stream offboard setpoints
    commands: List[Command] = field(default_factory=list)


def step_toward(current: np.ndarray, goal: np.ndarray, max_step: float) -> np.ndarray:
    """Move current toward goal by at most max_step."""
    delta = goal - current
    distance = float(np.linalg.norm(delta))
    if distance <= max_step:
        return goal.copy()
    return current + delta * (max_step / distance)


class Mission:
    """The mission from PLAN.md's state table, one step() per control tick."""

    def __init__(self, config: MissionConfig, target_lat: float, target_lon: float):
        self.config = config
        self.state = State.PREFLIGHT
        # Log lines for the node to print, oldest first. The node clears it.
        self.messages: List[str] = []
        self._target_latlon = (target_lat, target_lon)
        self._target_ne: Optional[np.ndarray] = None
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
        self._last_sent: Dict[Command, float] = {}

    # Operator requests

    def request_abort(self) -> Tuple[bool, str]:
        if self.state in (State.DONE, State.OVERRIDDEN, State.RTL):
            return False, f'Nothing to abort ({self.state.value})'
        self._abort_requested = True
        return True, 'Aborting'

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
            State.HOLD: self._hold_state,
            State.LAND: self._land,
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
        target = np.array(project(*self._target_latlon, *v.ref_latlon))
        distance = float(np.linalg.norm(target - v.position[:2]))
        if distance > self.config.max_target_distance:
            return f'Target coordinate is {distance:.0f} m away; check target_lat and target_lon'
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
        self._log(f'Target coordinate at local ({self._target_ne[0]:.1f}, '
                  f'{self._target_ne[1]:.1f}) m')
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
        output = self._move(goal_height=self.config.cruise_height, speed_z=self.config.climb_speed)
        if self._height(v) >= self.config.cruise_height - 0.3:
            self._enter(State.TRANSIT)
        return output

    def _transit(self, v: VehicleState) -> Output:
        output = self._move(
            goal_xy=self._target_ne, speed_xy=self.config.transit_speed,
            goal_height=self.config.cruise_height, speed_z=self.config.climb_speed)
        if np.linalg.norm(v.position[:2] - self._target_ne) < self.config.arrive_radius:
            self._enter(State.HOLD if self.config.end == 'transit' else State.ACQUIRE)
        return output

    def _acquire(self, v: VehicleState) -> Output:
        if self._target_seen(v) is not None:
            self._enter(State.ALIGN)
            return self._align(v)
        if v.time - self._state_start > self.config.acquire_timeout:
            self._enter(State.ABORT, 'target not found')
            return self._abort(v)
        return self._hold()

    def _align(self, v: VehicleState) -> Output:
        target = self._target_seen(v)
        if target is None:
            self._enter(State.ABORT, 'target lost')
            return self._abort(v)
        output = self._move(goal_xy=target, speed_xy=self.config.align_speed)
        if np.linalg.norm(v.position[:2] - target) < self.config.align_radius:
            self._enter(State.HOLD if self.config.end == 'align' else State.DESCEND)
        return output

    def _descend(self, v: VehicleState) -> Output:
        cfg = self.config
        height, land_height = self._height(v), cfg.land_height_without_dot
        if v.target is not None and v.target.landed_down is not None:
            height, land_height = v.target.landed_down - float(v.position[2]), cfg.land_height

        committed = cfg.end == 'land' and height < cfg.commit_height
        target = self._target_seen(
            v, cfg.commit_lost_timeout if committed else cfg.target_lost_timeout)
        if target is None:
            if committed:
                self._enter(State.LAND, f'target lost at {height:.1f} m')
                return self._land(v)
            self._enter(State.ABORT, 'target lost')
            return self._abort(v)

        error = float(np.linalg.norm(v.position[:2] - target))
        if self._paused and error < cfg.align_radius:
            self._paused = False
            self._log('Back over the target: descending')
        elif not self._paused and error > cfg.realign_radius:
            self._paused = True
            self._log(f'{error:.1f} m off the target: holding height to re-align')

        goal_height = None
        # Don't let the height setpoint run more than 1 m ahead of the drone
        if not self._paused and self._setpoint[2] - v.position[2] < 1.0:
            goal_height = cfg.slow_below_height if cfg.end == 'descend' else land_height - 0.5
            goal_height += self._height(v) - height  # _move measures from the pad
        speed_z = cfg.descent_speed if height > cfg.slow_below_height else cfg.slow_descent_speed
        output = self._move(
            goal_xy=target, speed_xy=cfg.align_speed, goal_height=goal_height, speed_z=speed_z)

        if cfg.end == 'descend' and height <= cfg.slow_below_height + 0.2:
            self._enter(State.HOLD)
        elif cfg.end == 'land' and height < land_height:
            self._enter(State.LAND)
        return output

    def _hold_state(self, v: VehicleState) -> Output:
        if v.time - self._state_start > self.config.hold_time:
            self._enter(State.LAND, 'test hold finished')
            return self._land(v)
        target = self._target_seen(v) if self.config.end != 'transit' else None
        if target is not None:
            return self._move(goal_xy=target, speed_xy=self.config.align_speed)
        return self._hold()

    def _abort(self, v: VehicleState) -> Output:
        output = self._move(goal_height=self.config.cruise_height, speed_z=self.config.climb_speed)
        if self._height(v) >= self.config.cruise_height - 0.3:
            if self._retries < self.config.max_retries:
                self._retries += 1
                self._enter(State.ACQUIRE, f'retry {self._retries} of {self.config.max_retries}')
            else:
                self._enter(State.RTL, 'out of retries')
        return output

    def _land(self, v: VehicleState) -> Output:
        return self._hand_over(v, NAV_STATE_AUTO_LAND, Command.LAND)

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

    def _target_seen(
        self, v: VehicleState, lost_timeout: Optional[float] = None
    ) -> Optional[np.ndarray]:
        """Return the estimate's (north, east) if it's valid and the target is in view."""
        if lost_timeout is None:
            lost_timeout = self.config.target_lost_timeout
        t = v.target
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
