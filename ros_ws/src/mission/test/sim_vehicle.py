"""A rough PX4 and estimator stand-in for testing the mission state machine."""

import math

from mission.state_machine import (
    Command,
    DISARM_REASON_AUTO_LAND,
    GRIPPER_CLOSED,
    GRIPPER_OPEN,
    NAV_STATE_AUTO_LAND,
    NAV_STATE_AUTO_RTL,
    NAV_STATE_OFFBOARD,
    PickupSighting,
    TargetInfo,
    VehicleState,
    wrap_angle,
    wrap_half_turn,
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

    With a pickup position, there's also a box on a GCP there, a second
    estimate of it (the box's size gives the height below 2.5 m), and a claw
    gripper_offset (forward, right) from the reference point. Closing the claw
    on the ground picks the box up if the claw is within grip_tolerance of it.
    Given box_yaw (its long side's heading), the estimate reports it below 4 m,
    and given jaw_axis_deg (which way the jaws close, clockwise from the nose),
    the claw misses if they're more than max_twist_deg from square to the box.

    In offboard, the heading follows the setpoint's yaw at up to yaw_rate.

    Like PX4, home is where it last armed (by command; the test's arming leaves it at the
    pad), and RTL flies there.
    """

    def __init__(self, target=(20.0, 5.0), pad_down=0.05, seed=0, pickup=None):
        self.time = 100.0
        self.position = np.array([0.0, 0.0, pad_down])
        self.pad = self.position.copy()
        self.home = self.pad.copy()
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
        self.heading = math.radians(90)
        self.yaw_setpoint = None
        self.yaw_rate = math.radians(60)  # rad/s
        self._sightings = 0
        self._last_detection = 0.0
        self._landed_down = None
        self._rng = np.random.default_rng(seed)

        # Pickup
        self.pickup = None if pickup is None else np.array(pickup, dtype=float)
        self.box = None if pickup is None else self.pickup.copy()  # None while carried
        self.carrying = False
        self.gripper = None             # What the gripper node last confirmed
        self.gripper_ok = True          # False: commands go unanswered
        self.gripper_offset = np.zeros(2)
        self.grip_tolerance = 0.04
        self.box_sticks = True          # False: the claw closes but misses the box
        self.accept_arm = True
        self.disarm_reason = None       # Set when PX4 disarms by itself after landing
        self.claw_at_grip = None        # Claw position when it last closed
        self.box_yaw = None             # Heading of the box's long side (rad)
        self.jaw_axis_deg = None        # Which way the jaws close (deg clockwise from the nose)
        self.max_twist_deg = 15.0
        self.twist_at_grip = None       # Jaws' angle from square to the box when it closed (deg)
        self._pending_gripper = None    # (time, position) of the next confirmation
        self._pickup_sightings = 0
        self._pickup_last = 0.0
        self._pickup_landed_down = None
        self._pickup_sighting = None
        self.estimates_paused_until = None  # Estimator nodes publish nothing until then
        # PX4's land mode slides sideways at this velocity (north, east, m/s) on the way down,
        # as on 12/6
        self.land_drift = np.zeros(2)
        self.box_height_error = 0.0     # The box's size puts the landed position this much lower
        self._last_target = None
        self._last_pickup_target = None

    def height(self):
        return self.pad[2] - self.position[2]

    def claw(self):
        """Where the claw really is (north, east)."""
        forward, right = self.gripper_offset
        c, s = math.cos(self.heading), math.sin(self.heading)
        return self.position[:2] + np.array([forward * c - right * s, forward * s + right * c])

    def state(self):
        horizontal = np.linalg.norm(self.position[:2] - self.target)
        if self.camera_ok and self.height() > 0.5 and horizontal < 0.8 * self.height():
            self._sightings += 1
            self._last_detection = self.time
            if self.dot_ok and self.height() < 4.0:
                self._landed_down = self.pad[2] + self.px4_down_error
        target = None
        if self._estimates_paused():
            target = self._last_target  # The mission keeps the last one it got
        elif self._sightings:
            estimate = self.target + self.estimate_offset + self._rng.normal(0.0, 0.02, 2)
            target = TargetInfo(
                valid=self._sightings >= 5, north=estimate[0], east=estimate[1],
                last_detection=self._last_detection, received=self.time,
                landed_down=self._landed_down)
        self._last_target = target
        return VehicleState(
            time=self.time, position=self.position + [0.0, 0.0, self.px4_down_error],
            heading=self.heading,
            armed=self.armed if self.status_known else None,
            nav_state=self.nav_state, failsafe=self.failsafe,
            ref_latlon=REF_LATLON, gps_fix_type=self.gps_fix_type, target=target,
            gripper=self.gripper, disarm_reason=self.disarm_reason, **self._pickup_state())

    def _pickup_state(self):
        if self.pickup is None:
            return {}
        horizontal = np.linalg.norm(self.position[:2] - self.pickup)
        if self.camera_ok and self.height() > 0.3 and horizontal < 0.8 * self.height():
            self._pickup_sightings += 1
            self._pickup_last = self.time
            self._pickup_sighting = PickupSighting(self.time, box=self.box is not None)
            if self.box is not None and self.height() < 2.5:
                self._pickup_landed_down = (
                    self.pad[2] + self.px4_down_error + self.box_height_error)
        target = None
        if self._estimates_paused():
            target = self._last_pickup_target
        elif self._pickup_sightings:
            estimate = self.pickup + self._rng.normal(0.0, 0.01, 2)
            box_yaw = None
            if self.box_yaw is not None and self._pickup_landed_down is not None:
                box_yaw = wrap_half_turn(self.box_yaw + self._rng.normal(0.0, math.radians(1.0)))
            target = TargetInfo(
                valid=self._pickup_sightings >= 5, north=estimate[0], east=estimate[1],
                last_detection=self._pickup_last, received=self.time,
                landed_down=self._pickup_landed_down, box_yaw=box_yaw)
        self._last_pickup_target = target
        return {'pickup_target': target, 'pickup_sighting': self._pickup_sighting}

    def _estimates_paused(self):
        return self.estimates_paused_until is not None and self.time < self.estimates_paused_until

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
            elif command == Command.ARM and self.accept_arm:
                if not self.armed and self.nav_state == NAV_STATE_OFFBOARD:
                    self.armed = True
                    self.home = self.position.copy()
            elif command in (Command.GRIP, Command.RELEASE) and self.gripper_ok:
                closed = command == Command.GRIP
                self._pending_gripper = (self.time + 0.5, closed)
        if output.setpoint is not None:
            self.setpoint = output.setpoint.position - [0.0, 0.0, self.px4_down_error]
            self.yaw_setpoint = output.setpoint.yaw

        if self._pending_gripper is not None and self.time >= self._pending_gripper[0]:
            self._move_claw(self._pending_gripper[1])
            self._pending_gripper = None

        if self.armed:
            if self.nav_state == NAV_STATE_OFFBOARD and self.setpoint is not None:
                self._fly_to(self.setpoint, dt)
                self._turn_to(self.yaw_setpoint, dt)
            elif self.nav_state == NAV_STATE_AUTO_LAND:
                self._descend(dt)
            elif self.nav_state == NAV_STATE_AUTO_RTL:
                home = np.array([self.home[0], self.home[1], self.position[2]])
                if np.linalg.norm(self.position[:2] - self.home[:2]) > 0.2:
                    self._fly_to(home, dt)
                else:
                    self._descend(dt)
        self.max_height = max(self.max_height, self.height())
        self.time += dt

    def _move_claw(self, closed):
        self.gripper = GRIPPER_CLOSED if closed else GRIPPER_OPEN
        if closed:
            self.claw_at_grip = self.claw()
            on_ground = self.height() < 0.01
            fits = True
            if self.jaw_axis_deg is not None and self.box_yaw is not None:
                jaws = self.heading + math.radians(self.jaw_axis_deg)
                self.twist_at_grip = abs(math.degrees(
                    wrap_half_turn(jaws - (self.box_yaw + math.pi / 2))))
                fits = self.twist_at_grip <= self.max_twist_deg
            if (self.box is not None and on_ground and self.box_sticks and fits
                    and np.linalg.norm(self.claw() - self.box) <= self.grip_tolerance):
                self.box = None
                self.carrying = True
        elif self.carrying:
            self.carrying = False
            self.box = self.claw().copy()  # Dropped wherever the claw is

    def _fly_to(self, goal, dt):
        step = (goal - self.position) * min(1.0, dt / 0.5)
        limit = 5.0 * dt
        length = np.linalg.norm(step)
        if length > limit:
            step *= limit / length
        self.position = self.position + step
        self.position[2] = min(self.position[2], self.pad[2])  # The ground stops it

    def _turn_to(self, yaw, dt):
        if yaw is None:
            return
        error = wrap_angle(yaw - self.heading)
        step = error * min(1.0, dt / 0.3)
        step = max(-self.yaw_rate * dt, min(self.yaw_rate * dt, step))
        self.heading = wrap_angle(self.heading + step)

    def _descend(self, dt):
        if self.position[2] < self.pad[2]:
            self.position[:2] += self.land_drift * dt
        self.position[2] = min(self.pad[2], self.position[2] + 0.7 * dt)
        if self.position[2] >= self.pad[2]:
            self.armed = False
            self.disarm_reason = DISARM_REASON_AUTO_LAND
