from mission.geo import reproject
from mission.state_machine import (
    Command,
    Mission,
    MissionConfig,
    NAV_STATE_OFFBOARD,
    State,
)
import numpy as np
import pytest
from sim_vehicle import NAV_STATE_POSCTL, REF_LATLON, SimVehicle

DT = 0.05
COORDINATE = (18.5, 4.0)  # Given coordinate: on the target, 1.8 m from its center


def make(coordinate=COORDINATE, **config):
    """
    Return a mission that has seen the drone disarmed on the pad.

    It ends on the target: what comes after landing there is in test_return.py.
    """
    lat, lon = reproject(*coordinate, *REF_LATLON)
    config = {'release_after_landing': False, 'return_after_landing': False, **config}
    mission = Mission(MissionConfig(**config), lat, lon)
    sim = SimVehicle()
    mission.step(sim.state())
    return mission, sim


def arm(sim):
    """Play the pilot arming the drone."""
    sim.armed = True


def run(mission, sim, seconds, until=None):
    for _ in range(int(seconds / DT)):
        sim.apply(mission.step(sim.state()), DT)
        if until is not None and until():
            return


def states_visited(mission):
    return [m.split('-> ')[1].split(':')[0] for m in mission.messages if '-> ' in m]


def outputs_for(mission, sim, seconds):
    outputs = []
    for _ in range(int(seconds / DT)):
        output = mission.step(sim.state())
        outputs.append(output)
        sim.apply(output, DT)
    return outputs


def test_waits_for_the_pilot_to_arm():
    mission, sim = make()
    outputs = outputs_for(mission, sim, 5)
    assert mission.state == State.PREFLIGHT
    assert all(o.setpoint is None and not o.commands for o in outputs)
    assert 'Ready: arm to start the mission' in mission.messages


def test_full_mission_lands_on_target():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    assert states_visited(mission) == [
        'ARMED', 'TAKEOFF', 'TRANSIT', 'ACQUIRE', 'ALIGN', 'DESCEND', 'LAND', 'DONE']
    assert not sim.armed
    assert np.linalg.norm(sim.position[:2] - sim.target) < 0.3
    assert sim.max_height < 12.5


def test_no_output_after_done():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    output = mission.step(sim.state())
    assert output.setpoint is None and not output.commands


def test_counts_down_before_taking_off():
    mission, sim = make()
    arm(sim)
    armed_at = sim.time
    outputs = outputs_for(mission, sim, 4.9)
    assert mission.state == State.ARMED
    # Setpoints stream during the countdown, but nothing asks PX4 to take off
    assert all(o.setpoint is not None and not o.commands for o in outputs)
    assert sim.height() == pytest.approx(0.0)
    assert [m for m in mission.messages if m.startswith('Taking off in')] == [
        f'Taking off in {s} s' for s in (5, 4, 3, 2, 1)]
    run(mission, sim, 2)
    first_offboard = next(t for t, c in sim.commands if c == Command.OFFBOARD)
    assert first_offboard - armed_at == pytest.approx(5.0, abs=DT)
    # The mission never arms or disarms; it only asks for offboard
    assert {c for _, c in sim.commands} == {Command.OFFBOARD}


def test_disarming_during_the_countdown_cancels():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 3)
    sim.armed = False
    run(mission, sim, 5)
    assert mission.state == State.PREFLIGHT
    assert not sim.commands
    assert sim.height() == pytest.approx(0.0)


def test_problem_during_the_countdown_cancels():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 2)
    sim.gps_fix_type = 3  # RTK fix lost
    run(mission, sim, 6)
    assert mission.state == State.PREFLIGHT
    assert any('No RTK' in m and 'arm again' in m for m in mission.messages)
    assert not sim.commands


def test_drone_armed_before_the_node_started_is_left_alone():
    lat, lon = reproject(*COORDINATE, *REF_LATLON)
    mission = Mission(MissionConfig(), lat, lon)
    sim = SimVehicle()
    arm(sim)  # Already armed when the mission first hears from PX4
    run(mission, sim, 3)
    assert mission.state == State.PREFLIGHT
    sim.armed = False
    run(mission, sim, 0.5)
    arm(sim)
    run(mission, sim, 0.5)
    assert mission.state == State.ARMED


def test_unknown_status_does_not_count_as_disarmed():
    lat, lon = reproject(*COORDINATE, *REF_LATLON)
    mission = Mission(MissionConfig(), lat, lon)
    sim = SimVehicle()
    sim.status_known = False  # No VehicleStatus yet; the drone is actually armed
    arm(sim)
    run(mission, sim, 1)
    sim.status_known = True
    run(mission, sim, 3)
    assert mission.state == State.PREFLIGHT


@pytest.mark.parametrize('fix_type, require, starts', [
    (3, True, False),
    (6, True, True),
    (3, False, True),
])
def test_rtk_fix_needed_when_required(fix_type, require, starts):
    mission, sim = make(require_rtk_fix=require)
    sim.gps_fix_type = fix_type
    run(mission, sim, 0.5)
    arm(sim)
    run(mission, sim, 2)
    assert (mission.state == State.ARMED) == starts
    if not starts:
        assert any('Armed, but not starting: No RTK' in m for m in mission.messages)


def test_target_far_away_is_refused():
    mission, sim = make(coordinate=(500.0, 0.0))
    assert any('500 m away' in m for m in mission.messages)
    arm(sim)
    run(mission, sim, 2)
    assert mission.state == State.PREFLIGHT


def test_disarm_before_takeoff_waits_for_arming_again():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 0.5)
    sim.armed = False
    run(mission, sim, 0.5)
    assert mission.state == State.PREFLIGHT
    arm(sim)
    run(mission, sim, 60, until=lambda: mission.state == State.TRANSIT)
    assert mission.state == State.TRANSIT


def test_px4_refusing_offboard_waits_for_a_new_arm():
    mission, sim = make()
    sim.accept_offboard = False
    arm(sim)
    run(mission, sim, 12)  # 5 s countdown, then 5 s of offboard requests
    assert mission.state == State.PREFLIGHT
    assert any('Disarm and arm again' in m for m in mission.messages)
    offboard_requests = [c for _, c in sim.commands if c == Command.OFFBOARD]
    assert 5 <= len(offboard_requests) <= 6  # About once a second
    # Still armed: nothing happens until the pilot disarms and arms again
    sim.accept_offboard = True
    run(mission, sim, 3)
    assert mission.state == State.PREFLIGHT
    sim.armed = False
    run(mission, sim, 0.5)
    arm(sim)
    run(mission, sim, 60, until=lambda: mission.state == State.TRANSIT)
    assert mission.state == State.TRANSIT


def test_target_never_found_retries_then_returns():
    mission, sim = make()
    sim.camera_ok = False
    arm(sim)
    run(mission, sim, 200, until=lambda: mission.state == State.DONE)
    assert states_visited(mission) == [
        'ARMED', 'TAKEOFF', 'TRANSIT', 'ACQUIRE', 'ABORT', 'ACQUIRE', 'ABORT', 'RTL', 'DONE']
    assert np.linalg.norm(sim.position[:2] - sim.pad[:2]) < 0.3


def test_target_lost_during_descent_then_found_again():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.DESCEND and sim.height() < 8)
    sim.camera_ok = False
    run(mission, sim, 3)
    sim.camera_ok = True
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    assert states_visited(mission) == [
        'ARMED', 'TAKEOFF', 'TRANSIT', 'ACQUIRE', 'ALIGN', 'DESCEND', 'ABORT',
        'ACQUIRE', 'ALIGN', 'DESCEND', 'LAND', 'DONE']
    assert np.linalg.norm(sim.position[:2] - sim.target) < 0.3


def test_steers_until_low_when_the_dot_gives_the_height():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.LAND)
    assert sim.height() == pytest.approx(0.8, abs=0.1)


def test_hands_over_higher_without_the_dot():
    mission, sim = make()
    sim.dot_ok = False
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.LAND)
    assert sim.height() == pytest.approx(2.0, abs=0.1)


@pytest.mark.parametrize('error', [-0.85, 0.85, 1.5])
def test_wrong_px4_height_does_not_change_the_handover(error):
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.TRANSIT)
    sim.px4_down_error = error
    run(mission, sim, 120, until=lambda: mission.state == State.LAND)
    assert sim.height() == pytest.approx(0.8, abs=0.1)
    run(mission, sim, 60, until=lambda: mission.state == State.DONE)
    assert 'ABORT' not in states_visited(mission)
    assert np.linalg.norm(sim.position[:2] - sim.target) < 0.3


def test_target_lost_near_the_ground_lands():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.DESCEND and sim.height() < 1.5)
    sim.camera_ok = False
    lost_at = sim.time
    run(mission, sim, 5, until=lambda: mission.state == State.LAND)
    assert sim.time - lost_at < mission.config.commit_lost_timeout + 0.2
    run(mission, sim, 60, until=lambda: mission.state == State.DONE)
    assert states_visited(mission)[-3:] == ['DESCEND', 'LAND', 'DONE']


def test_partial_descent_still_aborts_when_the_target_is_lost():
    mission, sim = make(end='descend', slow_below_height=0.5, descent_speed=0.3)
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.DESCEND and sim.height() < 1.8)
    sim.camera_ok = False
    run(mission, sim, 3)
    assert 'ABORT' in states_visited(mission)
    assert 'LAND' not in states_visited(mission)


def test_descent_pauses_to_realign():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.DESCEND and sim.height() < 9)
    sim.estimate_offset = np.array([1.5, 0.0])  # Estimate jumps 1.5 m north
    height_at_jump = sim.height()
    run(mission, sim, 1.0)
    assert any('re-align' in m for m in mission.messages)
    assert sim.height() > height_at_jump - 1.0  # Stopped descending
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    assert np.linalg.norm(sim.position[:2] - (sim.target + [1.5, 0.0])) < 0.3


def test_pilot_takeover_stops_all_output():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 60, until=lambda: mission.state == State.TRANSIT)
    sim.nav_state = NAV_STATE_POSCTL
    mission.step(sim.state())
    assert mission.state == State.OVERRIDDEN
    for _ in range(20):
        output = mission.step(sim.state())
        assert output.setpoint is None and not output.commands
    # Even back in offboard, the mission stays hands off
    sim.nav_state = NAV_STATE_OFFBOARD
    assert mission.step(sim.state()).setpoint is None


def test_failsafe_stops_the_mission():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 60, until=lambda: mission.state == State.TRANSIT)
    sim.failsafe = True
    mission.step(sim.state())
    assert mission.state == State.OVERRIDDEN


def test_operator_abort_returns_home():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 60, until=lambda: mission.state == State.TRANSIT)
    run(mission, sim, 2)
    ok, _ = mission.request_abort()
    assert ok
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    assert 'RTL' in states_visited(mission)
    assert np.linalg.norm(sim.position[:2] - sim.pad[:2]) < 0.3
    assert not sim.armed


def test_abort_before_takeoff_just_stops():
    mission, sim = make()
    arm(sim)
    mission.step(sim.state())
    mission.request_abort()
    output = mission.step(sim.state())
    assert mission.state == State.DONE
    assert output.setpoint is None


@pytest.mark.parametrize('end, hold_height, hold_near', [
    ('transit', 12.0, COORDINATE),
    ('align', 12.0, (20.0, 5.0)),
    ('descend', 4.0, (20.0, 5.0)),
])
def test_test_flight_endings(end, hold_height, hold_near):
    mission, sim = make(end=end, hold_time=5.0)
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.HOLD)
    run(mission, sim, 4.0)  # Settle while holding
    assert sim.height() == pytest.approx(hold_height, abs=0.4)
    assert np.linalg.norm(sim.position[:2] - np.array(hold_near)) < 0.5
    run(mission, sim, 60, until=lambda: mission.state == State.DONE)
    assert states_visited(mission)[-3:] == ['HOLD', 'LAND', 'DONE']


@pytest.mark.parametrize('transit_decel, slow', [(1.0, True), (0.0, False)])
def test_slows_down_before_reaching_the_coordinate(transit_decel, slow):
    mission, sim = make(transit_decel=transit_decel)
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.TRANSIT)
    before = sim.position.copy()
    while mission.state == State.TRANSIT:
        before = sim.position.copy()
        sim.apply(mission.step(sim.state()), DT)
    speed = np.linalg.norm(sim.position[:2] - before[:2]) / DT
    # Arriving slowly keeps the drone from tilting hard as it stops, which swings the view
    assert (speed < 1.0) == slow
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert states_visited(mission)[-2:] == ['LAND', 'DONE']


@pytest.mark.parametrize('settle_time, decel, stopped', [(1.0, 0.5, True), (0.0, 0.0, False)])
def test_stops_over_the_target_before_descending(settle_time, decel, stopped):
    # 12/6: the descents began as the drone came within 0.3 m at over 1 m/s, and it flew
    # 0.5-0.75 m past
    mission, sim = make(align_settle_time=settle_time, align_decel=decel)
    arm(sim)
    before = sim.position.copy()
    while mission.state != State.DESCEND:
        before = sim.position.copy()
        sim.apply(mission.step(sim.state()), DT)
    speed = np.linalg.norm(sim.position[:2] - before[:2]) / DT
    assert (speed < 0.2) == stopped
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    assert np.linalg.norm(sim.position[:2] - sim.target) < 0.3


def test_descends_anyway_if_gusts_never_let_it_stay_over_the_target():
    mission, sim = make()
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.ALIGN)
    started = sim.time
    steps = 0
    while mission.state == State.ALIGN and sim.time - started < 30:
        if steps % 12 == 0:   # A shove every 0.6 s: back within 0.3 m, but never for 1 s
            sim.position[:2] = sim.target + np.array([0.5, 0.0])
        sim.apply(mission.step(sim.state()), DT)
        steps += 1
    assert mission.state == State.DESCEND
    assert 10.0 < sim.time - started < 11.5


@pytest.mark.parametrize('offset', [(-0.1, 0.0), (0.15, -0.05)])
def test_lands_the_claw_not_the_reference_point_on_the_target(offset):
    # Without a pickup too: the claw is what lets go of the box
    mission, sim = make(gripper_offset=offset)
    sim.gripper_offset = np.array(offset)
    arm(sim)
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    assert states_visited(mission)[-2:] == ['LAND', 'DONE']
    assert np.linalg.norm(sim.claw() - sim.target) < 0.05
    assert np.linalg.norm(sim.position[:2] - sim.target) > 0.08
