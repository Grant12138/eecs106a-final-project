"""Mission state machine. Pure Python; the node feeds it an Observation each tick.

Two delivery modes:
- 'land'    (current goal): SEARCH -> APPROACH -> ALIGN -> DESCEND -> TOUCHDOWN -> DONE
- 'release' (later):        SEARCH -> APPROACH -> ALIGN -> RELEASE -> RETREAT -> LAND -> DONE
ALIGN is the uncertainty gate in both modes: horizontal error AND position std must be
below thresholds for `align_hold_time` before committing.
"""
from dataclasses import dataclass
from enum import Enum, auto


class State(Enum):
    IDLE = auto()
    SEARCH = auto()
    APPROACH = auto()
    ALIGN = auto()
    DESCEND = auto()     # land mode: controlled descent while still servoing on the target
    TOUCHDOWN = auto()   # land mode: below touchdown height -> issue land command
    RELEASE = auto()     # release mode: trigger the payload mechanism
    RETREAT = auto()     # release mode: climb away after release
    LAND = auto()        # release mode / abort: land in place
    DONE = auto()
    ABORT = auto()


@dataclass
class Thresholds:
    mode: str = 'land'                # 'land' | 'release'
    approach_radius: float = 0.5      # m: APPROACH -> ALIGN inside this horizontal error
    commit_radius: float = 0.10       # m: horizontal error to commit (descend / release)
    commit_std_max: float = 0.08      # m: xy position std must be below this (uncertainty gate)
    align_hold_time: float = 1.0      # s: must stay inside the window this long
    descend_abort_radius: float = 0.25  # m: land mode, drift beyond this during DESCEND -> back to ALIGN
    touchdown_height: float = 0.25    # m: land mode, below this -> TOUCHDOWN (hand over to autoland)
    lost_timeout: float = 2.0         # s without detection -> SEARCH (not during DESCEND below blind_height)
    blind_height: float = 0.6         # m: below this the target may leave the camera view; trust the filter
    abort_timeout: float = 20.0       # s without detection -> ABORT
    retreat_time: float = 2.0


@dataclass
class Observation:
    t: float
    detected: bool
    time_since_detection: float
    horizontal_error: float
    position_std: float
    height: float = 1.0               # drone height above ground (m)
    battery_ok: bool = True


class MissionFSM:
    def __init__(self, th: Thresholds = Thresholds()):
        self.th = th
        self.state = State.IDLE
        self._t_enter = 0.0
        self._t_in_window = None
        self.release_commanded = False
        self.land_commanded = False

    def start(self, t: float):
        self.release_commanded = self.land_commanded = False
        self._transition(State.SEARCH, t)

    def _transition(self, s: State, t: float):
        self.state = s
        self._t_enter = t
        self._t_in_window = None

    def time_in_state(self, t: float) -> float:
        return t - self._t_enter

    def step(self, o: Observation) -> State:
        th, s, t = self.th, self.state, o.t
        if s in (State.IDLE, State.DONE, State.ABORT):
            return s
        if not o.battery_ok:
            self._transition(State.ABORT, t); self.land_commanded = True; return self.state

        tracking_states = (State.SEARCH, State.APPROACH, State.ALIGN, State.DESCEND)
        if s in tracking_states and o.time_since_detection > th.abort_timeout:
            self._transition(State.ABORT, t); self.land_commanded = True; return self.state
        if s in (State.APPROACH, State.ALIGN) and o.time_since_detection > th.lost_timeout:
            self._transition(State.SEARCH, t); return self.state
        if s == State.DESCEND and o.height > th.blind_height and o.time_since_detection > th.lost_timeout:
            self._transition(State.SEARCH, t); return self.state

        if s == State.SEARCH:
            if o.detected:
                self._transition(State.APPROACH, t)
        elif s == State.APPROACH:
            if o.horizontal_error < th.approach_radius:
                self._transition(State.ALIGN, t)
        elif s == State.ALIGN:
            inside = o.horizontal_error < th.commit_radius and o.position_std < th.commit_std_max
            if inside:
                self._t_in_window = self._t_in_window or t
                if t - self._t_in_window >= th.align_hold_time:
                    self._transition(State.DESCEND if th.mode == 'land' else State.RELEASE, t)
            else:
                self._t_in_window = None          # uncertainty-aware wait
        elif s == State.DESCEND:
            if o.horizontal_error > th.descend_abort_radius and o.height > th.blind_height:
                self._transition(State.ALIGN, t)  # drifted off; re-align before continuing
            elif o.height <= th.touchdown_height:
                self._transition(State.TOUCHDOWN, t)
        elif s == State.TOUCHDOWN:
            self.land_commanded = True
            self._transition(State.DONE, t)
        elif s == State.RELEASE:
            self.release_commanded = True
            self._transition(State.RETREAT, t)
        elif s == State.RETREAT:
            if t - self._t_enter > th.retreat_time:
                self._transition(State.LAND, t)
        elif s == State.LAND:
            self.land_commanded = True
            self._transition(State.DONE, t)
        return self.state
