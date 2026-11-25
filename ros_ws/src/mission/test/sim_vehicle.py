"""A rough PX4 and estimator stand-in for testing the mission state machine."""

import math

from mission.state_machine import (
    Command,
    NAV_STATE_AUTO_LAND,
    NAV_STATE_AUTO_RTL,
    NAV_STATE_OFFBOARD,
    TargetInfo,
    VehicleState,
)
import numpy as np

NAV_STATE_POSCTL = 2
REF_LATLON = (37.8719, -122.2585)


class SimVehicle:
    """
    Follow offboard setpoints and obey mode commands, roughly like PX4.

    The pilot is played by the test: it arms by setting armed = True. Also
    fakes the target estimator: the target counts as seen whenever it's within
    0.8 x height of the drone horizontally (inside the camera's view). The
    center dot gives the height below 4 m.

    position is where the drone really is. PX4 reports it px4_down_error lower
    (higher if negative), and follows setpoints in its own, wrong height.
    """

    def __init__(self, target=(20.0, 5.0), pad_down=0.05, seed=0):
        self.time = 100.0
        self.position = np.array([0.0, 0.0, pad_down])
        self.pad = self.position.copy()
        self.armed = False
        self.nav_state = NAV_STATE_POSCTL
        self.failsafe = False
        self.gps_fix_type = 6
        self.target = np.array(target, dtype=float)
        self.camera_ok = True
        self.accept_offboard = True
        self.status_known = True
        self.estimate_offset = np.zeros(2)
        self.dot_ok = True
        self.px4_down_error = 0.0
        self.setpoint = None
        self.commands = []
        self.max_height = 0.0
        self._sightings = 0
        self._last_detection = 0.0
        self._landed_down = None
        self._rng = np.random.default_rng(seed)

    def height(self):
        return self.pad[2] - self.position[2]

    def state(self):
        horizontal = np.linalg.norm(self.position[:2] - self.target)
        if self.camera_ok and self.height() > 0.5 and horizontal < 0.8 * self.height():
            self._sightings += 1
            self._last_detection = self.time
            if self.dot_ok and self.height() < 4.0:
                self._landed_down = self.pad[2] + self.px4_down_error
        target = None
        if self._sightings:
            estimate = self.target + self.estimate_offset + self._rng.normal(0.0, 0.02, 2)
            target = TargetInfo(
                valid=self._sightings >= 5, north=estimate[0], east=estimate[1],
                last_detection=self._last_detection, received=self.time,
                landed_down=self._landed_down)
        return VehicleState(
            time=self.time, position=self.position + [0.0, 0.0, self.px4_down_error],
            heading=math.radians(90),
            armed=self.armed if self.status_known else None,
            nav_state=self.nav_state, failsafe=self.failsafe,
            ref_latlon=REF_LATLON, gps_fix_type=self.gps_fix_type, target=target)

    def apply(self, output, dt=0.05):
        for command in output.commands:
            self.commands.append((self.time, command))
            if command == Command.OFFBOARD and output.setpoint is not None:
                if self.accept_offboard:
                    self.nav_state = NAV_STATE_OFFBOARD
            elif command == Command.LAND and self.armed:
                self.nav_state = NAV_STATE_AUTO_LAND
            elif command == Command.RTL and self.armed:
                self.nav_state = NAV_STATE_AUTO_RTL
        if output.setpoint is not None:
            self.setpoint = output.setpoint.position - [0.0, 0.0, self.px4_down_error]

        if self.armed:
            if self.nav_state == NAV_STATE_OFFBOARD and self.setpoint is not None:
                self._fly_to(self.setpoint, dt)
            elif self.nav_state == NAV_STATE_AUTO_LAND:
                self._descend(dt)
            elif self.nav_state == NAV_STATE_AUTO_RTL:
                home = np.array([self.pad[0], self.pad[1], self.position[2]])
                if np.linalg.norm(self.position[:2] - self.pad[:2]) > 0.2:
                    self._fly_to(home, dt)
                else:
                    self._descend(dt)
        self.max_height = max(self.max_height, self.height())
        self.time += dt

    def _fly_to(self, goal, dt):
        step = (goal - self.position) * min(1.0, dt / 0.5)
        limit = 5.0 * dt
        length = np.linalg.norm(step)
        if length > limit:
            step *= limit / length
        self.position = self.position + step

    def _descend(self, dt):
        self.position[2] = min(self.pad[2], self.position[2] + 0.7 * dt)
        if self.position[2] >= self.pad[2]:
            self.armed = False
