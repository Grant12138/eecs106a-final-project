import math

from mission.geo import reproject
from mission.state_machine import (
    Command,
    GRIPPER_CLOSED,
    Mission,
    MissionConfig,
    NAV_STATE_OFFBOARD,
    State,
    wrap_angle,
    wrap_half_turn,
)
import numpy as np
import pytest
from sim_vehicle import NAV_STATE_POSCTL, REF_LATLON, SimVehicle

DT = 0.05
TARGET = (20.0, 5.0)
TARGET_COORDINATE = (18.5, 4.0)    # Given coordinates are a little off
PICKUP = (-10.0, 8.0)
PICKUP_COORDINATE = (-9.0, 7.0)
FULL_FLIGHT = [
    'ARMED', 'TAKEOFF', 'TRANSIT', 'ACQUIRE', 'ALIGN', 'DESCEND', 'FINAL', 'LAND', 'GRIP', 'REARM',
    'VERIFY', 'TAKEOFF', 'TRANSIT', 'ACQUIRE', 'ALIGN', 'DESCEND', 'LAND', 'RELEASE', 'DONE']


def make(gripper_offset=(0.0, 0.0), **config):
    """
    Return a pickup-and-delivery mission that has seen the drone disarmed on the pad.

    It ends on the target: flying back from there is in test_return.py.
    """
    lat, lon = reproject(*TARGET_COORDINATE, *REF_LATLON)
    config = {'release_after_landing': False, 'return_after_landing': False, **config}
    pickup_lat, pickup_lon = reproject(*PICKUP_COORDINATE, *REF_LATLON)
    mission = Mission(
        MissionConfig(gripper_offset=gripper_offset, **config), lat, lon, pickup_lat, pickup_lon)
    sim = SimVehicle(target=TARGET, pickup=PICKUP)
    sim.gripper_offset = np.array(gripper_offset)
    mission.step(sim.state())
    return mission, sim


def run(mission, sim, seconds, until=None):
    for _ in range(int(seconds / DT)):
        sim.apply(mission.step(sim.state()), DT)
        if until is not None and until():
            return


def fly(mission, sim, seconds=300):
    sim.armed = True  # The pilot arms
    run(mission, sim, seconds, until=lambda: mission.state == State.DONE)


def states_visited(mission):
    return [m.split('-> ')[1].split(':')[0] for m in mission.messages if '-> ' in m]


def test_picks_up_the_box_and_delivers_it():
    mission, sim = make()
    fly(mission, sim)
    assert states_visited(mission) == FULL_FLIGHT
    assert any('Box picked up: the GCP is empty' in m for m in mission.messages)
    assert np.linalg.norm(sim.claw_at_grip - PICKUP) < 0.05
    assert not sim.carrying
    assert np.linalg.norm(sim.box - TARGET) < 0.3
    assert not sim.armed
    # The drone armed itself once, on the box
    assert [c for _, c in sim.commands].count(Command.ARM) == 1
    assert sim.max_height < 12.5


@pytest.mark.parametrize('offset', [(0.15, -0.05), (-0.2, 0.1)])
def test_puts_the_claw_not_the_reference_point_over_the_box(offset):
    mission, sim = make(gripper_offset=offset)
    fly(mission, sim)
    assert states_visited(mission) == FULL_FLIGHT
    assert np.linalg.norm(sim.claw_at_grip - PICKUP) < 0.05
    # And the box, not the reference point, over the target
    assert np.linalg.norm(sim.box - TARGET) < 0.3


def test_wrong_claw_offset_misses_the_box():
    mission, sim = make()
    sim.gripper_offset = np.array([0.15, 0.0])  # The mission thinks the claw is centered
    fly(mission, sim)
    assert np.linalg.norm(sim.claw_at_grip - PICKUP) > 0.1
    assert any('still on the GCP' in m for m in mission.messages)


def test_flies_the_pickup_leg_lower():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 120, until=lambda: mission.state == State.ACQUIRE)
    assert sim.height() == pytest.approx(6.0, abs=0.4)


def test_opens_the_claw_on_the_way_and_waits_for_it():
    mission, sim = make()
    sim.gripper_ok = False  # Gripper node not answering
    sim.armed = True
    run(mission, sim, 120, until=lambda: mission.state == State.ALIGN)
    run(mission, sim, 5)
    assert mission.state == State.ALIGN  # Aligned, but won't descend with the claw shut
    assert sim.height() > 5.5
    assert any(c == Command.RELEASE for _, c in sim.commands)
    sim.gripper_ok = True
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert states_visited(mission) == FULL_FLIGHT


def test_claw_that_never_opens_aborts():
    mission, sim = make(gripper_timeout=5.0)
    sim.gripper_ok = False
    fly(mission, sim)
    assert any('the claw did not open' in m for m in mission.messages)
    assert 'DESCEND' not in states_visited(mission)
    assert states_visited(mission)[-2:] == ['RTL', 'DONE']


def test_steers_down_over_the_box_and_hands_over_just_above_it():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 200, until=lambda: mission.state == State.FINAL)
    assert sim.height() == pytest.approx(0.4, abs=0.1)
    assert np.linalg.norm(sim.claw() - PICKUP) < 0.06
    run(mission, sim, 20, until=lambda: mission.state == State.LAND)
    assert sim.height() < mission.config.pickup_handover_height + 0.01
    assert np.linalg.norm(sim.claw() - PICKUP) < 0.06


def test_box_left_behind_is_picked_up_on_the_retry():
    mission, sim = make()
    sim.box_sticks = False
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.VERIFY and sim.height() > 1.9)
    sim.box_sticks = True
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    visited = states_visited(mission)
    assert visited.count('GRIP') == 2
    assert any('retry 1 of 1' in m for m in mission.messages)
    assert np.linalg.norm(sim.box - TARGET) < 0.3
    assert visited[-2:] == ['RELEASE', 'DONE']


def test_out_of_pickup_retries_goes_on_to_the_target():
    mission, sim = make()
    sim.box_sticks = False
    fly(mission, sim)
    assert states_visited(mission).count('GRIP') == 2
    assert any('out of retries' in m for m in mission.messages)
    # Still opens the claw on the target, in case the check was wrong and the box came along
    assert states_visited(mission)[-3:] == ['LAND', 'RELEASE', 'DONE']
    assert np.linalg.norm(sim.position[:2] - TARGET) < 0.3


def test_drone_that_will_not_arm_again_stays_on_the_box():
    mission, sim = make()
    sim.accept_arm = False
    fly(mission, sim)
    assert states_visited(mission)[-2:] == ['REARM', 'DONE']
    assert not sim.armed
    assert sim.carrying
    assert np.linalg.norm(sim.position[:2] - PICKUP) < 0.1


@pytest.mark.parametrize('pickup_end, last_states', [
    ('transit', ['HOLD', 'LAND', 'DONE']),
    ('align', ['HOLD', 'LAND', 'DONE']),
    ('descend', ['HOLD', 'LAND', 'DONE']),
    ('land', ['FINAL', 'LAND', 'DONE']),
    ('grip', ['LAND', 'GRIP', 'DONE']),
])
def test_pickup_test_endings(pickup_end, last_states):
    mission, sim = make(pickup_end=pickup_end, hold_time=3.0)
    fly(mission, sim)
    assert states_visited(mission)[-3:] == last_states
    assert np.linalg.norm(sim.position[:2] - PICKUP) < 1.5  # Never left for the target
    assert [c for _, c in sim.commands].count(Command.ARM) == 0
    assert sim.carrying == (pickup_end == 'grip')
    if pickup_end in ('transit', 'align', 'descend', 'land'):
        assert Command.GRIP not in [c for _, c in sim.commands]


def test_descend_ending_holds_low_over_the_box():
    mission, sim = make(pickup_end='descend', hold_time=5.0)
    sim.armed = True
    run(mission, sim, 200, until=lambda: mission.state == State.HOLD)
    run(mission, sim, 3)
    assert sim.height() == pytest.approx(1.5, abs=0.3)


def test_abort_while_gripping_just_stops():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.GRIP)
    mission.request_abort()
    run(mission, sim, 5)
    assert mission.state == State.DONE
    assert not sim.armed


def test_pickup_coordinate_far_away_is_refused():
    lat, lon = reproject(*TARGET_COORDINATE, *REF_LATLON)
    pickup_lat, pickup_lon = reproject(500.0, 0.0, *REF_LATLON)
    mission = Mission(MissionConfig(), lat, lon, pickup_lat, pickup_lon)
    sim = SimVehicle(pickup=PICKUP)
    mission.step(sim.state())
    assert any('Pickup coordinate is 500 m away' in m for m in mission.messages)
    sim.armed = True
    run(mission, sim, 2)
    assert mission.state == State.PREFLIGHT


def test_gripper_state_is_what_the_mission_waits_for():
    mission, sim = make(pickup_end='grip')
    fly(mission, sim)
    assert sim.gripper == GRIPPER_CLOSED


def test_bad_pickup_end_is_rejected():
    with pytest.raises(ValueError):
        MissionConfig(pickup_end='fly away')


def test_pilot_disarming_during_the_landing_never_grips_or_arms_again():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.LAND and sim.height() < 0.3)
    sim.armed = False
    sim.disarm_reason = 2  # The pilot's disarm switch
    run(mission, sim, 20)
    assert mission.state == State.DONE
    assert any('not by PX4 after landing' in m for m in mission.messages)
    assert not {Command.GRIP, Command.ARM} & {c for _, c in sim.commands}
    assert not sim.armed


def test_pilot_taking_the_drone_while_it_arms_again_stops_the_mission():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.REARM)
    run(mission, sim, 1.2, until=lambda: sim.nav_state == NAV_STATE_OFFBOARD)
    assert sim.nav_state == NAV_STATE_OFFBOARD and not sim.armed
    sim.nav_state = NAV_STATE_POSCTL  # The pilot flips the mode switch
    mission.step(sim.state())
    assert mission.state == State.OVERRIDDEN
    for _ in range(40):
        output = mission.step(sim.state())
        assert output.setpoint is None and not output.commands


def test_pilot_arming_during_the_grip_stops_the_mission():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.GRIP)
    sim.armed = True
    mission.step(sim.state())
    assert mission.state == State.OVERRIDDEN


def test_goes_on_if_it_cannot_see_the_gcp_to_check():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.VERIFY)
    sim.camera_ok = False
    run(mission, sim, 10, until=lambda: mission.state != State.VERIFY)
    sim.camera_ok = True
    assert any('could not check for the box' in m for m in mission.messages)
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert states_visited(mission)[-3:] == ['LAND', 'RELEASE', 'DONE']
    assert np.linalg.norm(sim.box - TARGET) < 0.3


# Turning the claw square to the box. The drone starts facing east (90 deg).

def twisted_box(box_yaw_deg, jaw_axis_deg=90.0, **config):
    """Return a pickup mission with the box turned and jaws closing jaw_axis_deg from the nose."""
    mission, sim = make(gripper_jaw_axis_deg=jaw_axis_deg, **config)
    sim.box_yaw = math.radians(box_yaw_deg)
    sim.jaw_axis_deg = jaw_axis_deg
    return mission, sim


def twist(sim):
    """How far the jaws are from closing straight across the box (deg)."""
    jaws = sim.heading + math.radians(sim.jaw_axis_deg)
    return abs(math.degrees(wrap_half_turn(jaws - (sim.box_yaw + math.pi / 2))))


@pytest.mark.parametrize('box_yaw, jaw_axis, turn', [
    (30, 90, -60),
    (-20, 0, -20),
    (80, 90, -10),
    (170, 90, 80),   # Not -100: either way across the box is fine
    (0, 0, 0),
])
def test_turns_the_jaws_square_to_the_box_the_short_way(box_yaw, jaw_axis, turn):
    mission, sim = twisted_box(box_yaw, jaw_axis)
    fly(mission, sim)
    assert states_visited(mission) == FULL_FLIGHT
    assert sim.twist_at_grip < 5.0
    assert np.linalg.norm(sim.box - TARGET) < 0.3
    # The delivery leg keeps the heading it landed on the box with
    assert math.degrees(wrap_angle(sim.heading - math.radians(90))) == pytest.approx(turn, abs=5)


def test_turns_the_claw_around_its_offset():
    mission, sim = twisted_box(30, gripper_offset=(0.15, -0.05))
    fly(mission, sim)
    assert states_visited(mission) == FULL_FLIGHT
    assert sim.twist_at_grip < 5.0
    assert np.linalg.norm(sim.claw_at_grip - PICKUP) < 0.05


def test_turns_while_holding_low_for_the_descend_ending():
    mission, sim = twisted_box(30, pickup_end='descend', hold_time=8.0)
    sim.armed = True
    run(mission, sim, 200, until=lambda: mission.state == State.HOLD)
    run(mission, sim, 6)
    assert twist(sim) < 3.0


def test_without_the_jaw_axis_it_keeps_its_heading_and_misses_a_turned_box():
    mission, sim = make()
    sim.box_yaw = 0.0          # Long side north-south
    sim.jaw_axis_deg = 90.0    # Facing east, the jaws close north-south: along the long side
    fly(mission, sim)
    assert sim.heading == pytest.approx(math.radians(90))
    assert sim.twist_at_grip == pytest.approx(90.0, abs=3)
    assert any('still on the GCP' in m for m in mission.messages)


def test_waits_over_the_box_until_square_then_goes_down_anyway():
    mission, sim = twisted_box(30)
    sim.yaw_rate = math.radians(1.0)  # Turns far too slowly to get there
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.FINAL)
    assert any('deg off the box' in m and 'going down anyway' in m for m in mission.messages)
    assert sim.height() == pytest.approx(0.4, abs=0.1)


# The leg decides which detector runs (mission/leg)

def test_reports_the_pickup_leg_until_the_box_is_checked():
    mission, sim = make()
    assert mission.leg == 'pickup'  # Before arming, so the bullseye detector idles from the start
    sim.armed = True
    legs = []
    for _ in range(int(300 / DT)):
        sim.apply(mission.step(sim.state()), DT)
        if not legs or legs[-1][0] != mission.state.name:
            legs.append((mission.state.name, mission.leg))
        if mission.state == State.DONE:
            break
    verify = [state for state, _ in legs].index('VERIFY')
    assert all(leg == 'pickup' for _, leg in legs[:verify + 1])
    assert all(leg == 'deliver' for _, leg in legs[verify + 1:])
    assert [state for state, _ in legs][verify + 1] == 'TAKEOFF'


def test_a_retry_stays_on_the_pickup_leg():
    mission, sim = make()
    sim.box_sticks = False
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.ALIGN and
        'GRIP' in states_visited(mission))
    assert mission.leg == 'pickup'


def test_without_a_pickup_it_is_only_ever_on_the_delivery_leg():
    lat, lon = reproject(*TARGET_COORDINATE, *REF_LATLON)
    mission = Mission(MissionConfig(), lat, lon)
    assert mission.leg == 'deliver'


# The pickup estimator paused for 1.2 s on 12/6 while the GCP was in view

@pytest.mark.parametrize('state', [State.ALIGN, State.DESCEND])
def test_rides_out_an_estimator_pause(state):
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == state)
    sim.estimates_paused_until = sim.time + 1.5
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert not any('target lost' in m for m in mission.messages)
    assert states_visited(mission) == FULL_FLIGHT


def test_an_estimator_that_stays_silent_still_loses_the_target():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.ALIGN)
    sim.estimates_paused_until = sim.time + 3.0
    run(mission, sim, 5)
    assert any('-> ABORT: target lost' in m for m in mission.messages)


# The last stretch: on 12/6 PX4's land mode slid the claw 18 cm in its last 0.4 m

@pytest.mark.parametrize('final_speed, picked_up', [(0.2, True), (0.0, False)])
def test_steering_down_beats_the_drift_of_px4s_landing(final_speed, picked_up):
    mission, sim = make(pickup_final_speed=final_speed)
    sim.land_drift = np.array([0.15, 0.1])   # About 0.18 m/s, as on 12/6
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.GRIP)
    run(mission, sim, 5, until=lambda: sim.claw_at_grip is not None)
    assert (np.linalg.norm(sim.claw_at_grip - PICKUP) < sim.grip_tolerance) == picked_up


def test_hands_over_when_it_stops_coming_down():
    mission, sim = make()
    sim.box_height_error = 0.15   # The ground is 15 cm higher than the box's size says
    fly(mission, sim)
    assert any('FINAL -> LAND: stopped coming down' in m for m in mission.messages)
    assert states_visited(mission) == FULL_FLIGHT
    assert np.linalg.norm(sim.claw_at_grip - PICKUP) < sim.grip_tolerance


def test_keeps_coming_down_after_the_camera_loses_the_box():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.FINAL)
    sim.camera_ok = False   # The box goes out of view on the way down
    run(mission, sim, 30, until=lambda: mission.state == State.GRIP)
    assert mission.state == State.GRIP
    assert not any('target lost' in m for m in mission.messages)
    sim.camera_ok = True
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert states_visited(mission) == FULL_FLIGHT
