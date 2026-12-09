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

@pytest.mark.parametrize('final_speed, on_the_box', [(0.2, True), (0.0, False)])
def test_steering_down_beats_the_drift_of_px4s_landing(final_speed, on_the_box):
    mission, sim = make(pickup_final_speed=final_speed)
    sim.land_drift = np.array([0.15, 0.1])   # About 0.18 m/s, as on 12/6
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.LAND)
    run(mission, sim, 10, until=lambda: not sim.armed)
    assert (np.linalg.norm(sim.claw() - PICKUP) < sim.grip_tolerance) == on_the_box


def test_hands_over_when_it_stops_coming_down():
    # Waiting higher, so the box is still in view there with the ground this much nearer
    mission, sim = make(pickup_land_height=0.6)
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


# 12/6: all three pickups missed the box. Below half a meter the wind fades, and the drone,
# still leaning into it, slid 0.2-0.4 m upwind while the mission went on down.

# The mission as flown that day
AS_FLOWN = {
    'align_decel': 0.0, 'align_settle_time': 0.0, 'pickup_hold_decel': 0.0,
    'pickup_settle_time': 0.0, 'pickup_settle_timeout': 5.0, 'pickup_final_wait': 0.0,
    'pickup_grip_radius': 0.0}


def first_touchdown(mission, sim):
    """Fly until PX4 has first landed at the box; return how far the claw is from it (m)."""
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.LAND)
    run(mission, sim, 20, until=lambda: not sim.armed)
    return float(np.linalg.norm(sim.claw() - PICKUP))


@pytest.mark.parametrize('wind', [(-1.4, -1.4), (2.0, 0.0), (0.0, -2.0)])
def test_waits_out_the_slide_in_the_wind_near_the_ground(wind):
    mission, sim = make(**AS_FLOWN)
    sim.wind = np.array(wind)
    assert first_touchdown(mission, sim) > 0.15
    assert sim.max_slide > 0.3

    mission, sim = make()
    sim.wind = np.array(wind)
    assert first_touchdown(mission, sim) < 0.06
    assert not any('going down anyway' in m for m in mission.messages)


def test_without_wind_it_does_not_stop_on_the_way_down():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.FINAL)
    started = sim.time
    run(mission, sim, 30, until=lambda: mission.state == State.LAND)
    # 0.35 m at 0.2 m/s
    assert sim.time - started < 2.5


def test_stops_coming_down_while_the_claw_is_off_the_box():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.FINAL)
    run(mission, sim, 0.5)
    sim.position[:2] += [0.12, 0.0]   # A gust
    height = sim.height()
    run(mission, sim, 0.5)
    assert mission.state == State.FINAL
    assert sim.height() > height - 0.02
    # Back over the box, it goes on down and picks it up
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert np.linalg.norm(sim.claw_at_grip - PICKUP) < sim.grip_tolerance
    assert states_visited(mission) == FULL_FLIGHT


def test_only_goes_on_down_once_it_is_well_back_over_the_box():
    # Going on at the edge of the radius, it would come down the whole way at the edge
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.FINAL)
    run(mission, sim, 0.5)
    sim.position[:2] += [0.12, 0.0]
    output = mission.step(sim.state())
    stopped_at = output.setpoint.position[2]
    for _ in range(200):
        if output.setpoint.position[2] > stopped_at + 1e-6:   # Coming down again
            break
        sim.apply(output, DT)
        output = mission.step(sim.state())
    off = np.linalg.norm(sim.position[:2] - output.setpoint.position[:2])
    assert off < 0.6 * mission.config.pickup_land_radius


def test_goes_down_anyway_once_it_has_waited_long_enough_on_the_way():
    mission, sim = make(pickup_final_wait=2.0)
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.FINAL)
    started = sim.time
    while mission.state == State.FINAL and sim.time - started < 20:
        sim.position[:2] = PICKUP + np.array([0.12, 0.0])   # Never lets it back
        sim.apply(mission.step(sim.state()), DT)
    assert mission.state == State.LAND
    assert any('after stopping for 2 s on the way down: going down anyway' in m
               for m in mission.messages)
    # The 2 s, then the rest of the way down
    assert 2.0 < sim.time - started < 5.0


# After landing: the mission knows where the claw is and where the box is

def test_landing_off_the_box_it_does_not_grip_and_tries_again():
    mission, sim = make(pickup_final_speed=0.0)   # PX4 lands from 0.4 m...
    sim.land_drift = np.array([0.3, 0.2])         # ...and slides 0.2 m on the way
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.REARM)
    assert any('too far to grip it: taking off to try again (retry 1 of 1)' in m
               for m in mission.messages)
    assert 'GRIP' not in states_visited(mission)
    assert Command.GRIP not in [c for _, c in sim.commands]
    assert np.linalg.norm(sim.claw() - PICKUP) > 0.15

    sim.land_drift = np.zeros(2)   # Calmer the second time
    run(mission, sim, 400, until=lambda: mission.state == State.DONE)
    visited = states_visited(mission)
    first_land = visited.index('LAND')
    # Climbs to the search height over the box and comes down on it again
    assert visited[first_land:first_land + 7] == [
        'LAND', 'REARM', 'TAKEOFF', 'ACQUIRE', 'ALIGN', 'DESCEND', 'LAND']
    assert visited.count('GRIP') == 1
    assert np.linalg.norm(sim.claw_at_grip - PICKUP) < sim.grip_tolerance
    assert np.linalg.norm(sim.box - TARGET) < 0.3
    assert mission.leg == 'deliver'


def test_stays_on_the_pickup_leg_while_it_tries_again():
    mission, sim = make(pickup_final_speed=0.0)
    sim.land_drift = np.array([0.3, 0.2])
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.ACQUIRE and
        'REARM' in states_visited(mission))
    assert mission.leg == 'pickup'
    assert sim.height() == pytest.approx(6.0, abs=0.4)
    assert np.linalg.norm(sim.position[:2] - PICKUP) < 1.0


def test_landing_off_the_box_again_it_stays_on_the_ground():
    mission, sim = make(pickup_final_speed=0.0)
    sim.land_drift = np.array([0.3, 0.2])
    fly(mission, sim, 500)
    visited = states_visited(mission)
    assert visited[-8:] == [
        'LAND', 'REARM', 'TAKEOFF', 'ACQUIRE', 'ALIGN', 'DESCEND', 'LAND', 'DONE']
    assert any('too far to grip it, out of retries' in m for m in mission.messages)
    assert 'GRIP' not in visited
    assert Command.GRIP not in [c for _, c in sim.commands]
    assert not sim.armed
    assert np.linalg.norm(sim.position[:2] - PICKUP) < 0.5
    # Armed itself once, to try again; never to leave without the box
    assert [c for _, c in sim.commands].count(Command.ARM) == 1


def test_the_grip_ending_never_arms_itself_after_landing_off_the_box():
    mission, sim = make(pickup_end='grip', pickup_final_speed=0.0)
    sim.land_drift = np.array([0.3, 0.2])
    fly(mission, sim)
    assert states_visited(mission)[-2:] == ['LAND', 'DONE']
    assert any('too far to grip it: leaving the claw open' in m for m in mission.messages)
    assert not {Command.GRIP, Command.ARM} & {c for _, c in sim.commands}


def test_without_a_grip_radius_it_always_grips():
    mission, sim = make(pickup_final_speed=0.0, pickup_grip_radius=0.0)
    sim.land_drift = np.array([0.3, 0.2])
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.GRIP)
    assert mission.state == State.GRIP


# Waiting over the box before the last stretch

def test_the_wait_over_the_box_starts_when_it_gets_there():
    # 12/6, 14:49: the wait started at 1.5 m, before the box's size had given the height,
    # and had 2 s left when the drone reached 0.4 m
    mission, sim = twisted_box(30)
    sim.yaw_rate = math.radians(1.0)   # Never gets square to the box: waits the whole time
    sim.box_size_ok = False
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.DESCEND and sim.height() < 1.5)
    run(mission, sim, 0.5)
    assert mission.state == State.DESCEND   # Waiting at 1.5 m for now
    sim.box_size_ok = True
    run(mission, sim, 60, until=lambda: sim.height() < 0.45)
    arrived = sim.time
    run(mission, sim, 60, until=lambda: mission.state == State.FINAL)
    assert sim.time - arrived == pytest.approx(mission.config.pickup_settle_timeout, abs=1.0)


def test_losing_sight_of_the_box_while_waiting_over_it_steers_down_on_where_it_was():
    # 12/6, 14:49: waiting there, the drone slid 0.43 m and the box left the camera's view.
    # A second of that used to hand PX4 the landing, wherever the drone had slid to.
    mission, sim = twisted_box(30)
    sim.yaw_rate = math.radians(1.0)   # Keeps it waiting
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.DESCEND and sim.height() < 0.42)
    run(mission, sim, 1.0)
    sim.camera_ok = False
    run(mission, sim, 5, until=lambda: mission.state != State.DESCEND)
    assert mission.state == State.FINAL
    assert any('lost sight of the box at 0.4' in m for m in mission.messages)
    run(mission, sim, 30, until=lambda: mission.state == State.LAND)
    assert any('FINAL -> LAND' in m and 'above the landing' in m for m in mission.messages)
    assert np.linalg.norm(sim.claw() - PICKUP) < 0.05


def test_losing_sight_of_the_box_before_getting_down_to_it_still_lands():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.DESCEND and sim.height() < 1.2)
    sim.camera_ok = False
    run(mission, sim, 5, until=lambda: mission.state != State.DESCEND)
    assert mission.state == State.LAND
    assert any('DESCEND -> LAND: target lost at' in m for m in mission.messages)


@pytest.mark.parametrize('settle_time, waits', [(1.0, True), (0.0, False)])
def test_stays_over_the_box_a_moment_before_the_last_stretch(settle_time, waits):
    # 12/6, 14:58: 3 cm from the box as it came through 0.4 m, so it went straight on down,
    # still sinking at 0.4 m/s, as the slide began
    mission, sim = make(pickup_settle_time=settle_time)
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.DESCEND and sim.height() < 0.4)
    arrived = sim.time
    run(mission, sim, 30, until=lambda: mission.state == State.FINAL)
    assert (sim.time - arrived >= 1.0) == waits


@pytest.mark.parametrize('hold_decel, gently', [(0.1, True), (0.0, False)])
def test_slows_down_coming_to_the_height_where_it_waits(hold_decel, gently):
    # 12/6: braking from 0.5 m/s at 0.4 m, it sank to 0.17 m before coming back
    mission, sim = make(pickup_hold_decel=hold_decel)
    sim.armed = True
    before = sim.position.copy()
    while not (mission.state == State.DESCEND and sim.height() < 0.4):
        before = sim.position.copy()
        sim.apply(mission.step(sim.state()), DT)
    sink_rate = (sim.position[2] - before[2]) / DT
    assert (sink_rate < 0.2) == gently
    lowest = sim.height()
    while mission.state == State.DESCEND:
        sim.apply(mission.step(sim.state()), DT)
        lowest = min(lowest, sim.height())
    assert (lowest > 0.36) == gently


# The last stretch, slower

@pytest.mark.parametrize('final_speed', [0.1, 0.05])
def test_a_slow_last_stretch_is_not_taken_for_resting_on_something(final_speed):
    mission, sim = make(pickup_final_speed=final_speed)
    fly(mission, sim)
    assert any('FINAL -> LAND' in m and 'above the landing' in m for m in mission.messages)
    assert states_visited(mission) == FULL_FLIGHT


@pytest.mark.parametrize('final_speed', [0.2, 0.05])
def test_resting_on_something_is_still_noticed_on_a_slow_last_stretch(final_speed):
    mission, sim = make(pickup_final_speed=final_speed, pickup_land_height=0.6)
    sim.box_height_error = 0.15
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.FINAL)
    run(mission, sim, 60, until=lambda: sim.height() < 0.01)
    on_the_ground = sim.time
    run(mission, sim, 60, until=lambda: mission.state == State.LAND)
    assert any('FINAL -> LAND: stopped coming down' in m for m in mission.messages)
    # 1 s at 0.2 m/s, 4 s at 0.05 m/s
    assert sim.time - on_the_ground == pytest.approx(0.2 / final_speed, abs=0.3)
