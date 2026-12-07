"""After landing on the target: open the claw, arm again, fly back to the launch point."""

from mission.geo import reproject
from mission.state_machine import (
    Command,
    GRIPPER_OPEN,
    Mission,
    MissionConfig,
    State,
)
import numpy as np
from sim_vehicle import NAV_STATE_POSCTL, REF_LATLON, SimVehicle

DT = 0.05
TARGET = (20.0, 5.0)
COORDINATE = (18.5, 4.0)  # Given coordinate: on the target, 1.8 m from its center
LAUNCH = (3.0, -2.0)      # Where the pilot arms
PICKUP = (-10.0, 8.0)
PICKUP_COORDINATE = (-9.0, 7.0)
TO_TARGET = ['ARMED', 'TAKEOFF', 'TRANSIT', 'ACQUIRE', 'ALIGN', 'DESCEND', 'LAND']
BACK = ['REARM', 'TAKEOFF', 'TRANSIT', 'LAND', 'DONE']


def make(pickup=False, **config):
    """Return a mission that has seen the drone disarmed at LAUNCH."""
    lat, lon = reproject(*COORDINATE, *REF_LATLON)
    pickup_latlon = reproject(*PICKUP_COORDINATE, *REF_LATLON) if pickup else (None, None)
    mission = Mission(MissionConfig(**config), lat, lon, *pickup_latlon)
    sim = SimVehicle(target=TARGET, pickup=PICKUP if pickup else None)
    sim.position[:2] = LAUNCH
    sim.pad = sim.position.copy()
    sim.home = sim.position.copy()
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


def land_on_target(mission, sim):
    """Fly until PX4 has landed on the target and disarmed."""
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.LAND and not sim.armed)


def states_visited(mission):
    return [m.split('-> ')[1].split(':')[0] for m in mission.messages if '-> ' in m]


def sent(sim, command):
    return [c for _, c in sim.commands].count(command)


def test_opens_the_claw_then_flies_back_and_lands_where_it_armed():
    mission, sim = make()
    land_on_target(mission, sim)
    assert np.linalg.norm(sim.position[:2] - TARGET) < 0.3
    assert sent(sim, Command.RELEASE) == 0
    run(mission, sim, 3, until=lambda: sim.gripper == GRIPPER_OPEN)
    assert sim.gripper == GRIPPER_OPEN
    assert not sim.armed and np.linalg.norm(sim.position[:2] - TARGET) < 0.3  # Still there

    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert states_visited(mission) == TO_TARGET + ['RELEASE'] + BACK
    assert mission.leg == 'return'
    assert np.linalg.norm(sim.position[:2] - LAUNCH) < 0.3
    assert any('m from the launch point' in m for m in mission.messages)
    assert not sim.armed
    assert sim.max_height < 12.5
    assert sent(sim, Command.ARM) == 1
    assert any('claw open; arming again to fly back to the launch point, 18 m away' in m
               for m in mission.messages)
    assert any('landed back at the launch point' in m for m in mission.messages)


def test_flies_back_even_if_the_claw_does_not_answer():
    mission, sim = make()
    sim.gripper_ok = False  # Gripper node not running, or the Pico not answering
    fly(mission, sim)
    assert states_visited(mission) == TO_TARGET + ['RELEASE'] + BACK
    assert any('the claw did not open' in m for m in mission.messages)
    assert np.linalg.norm(sim.position[:2] - LAUNCH) < 0.3


def test_return_without_opening_the_claw():
    mission, sim = make(release_after_landing=False)
    fly(mission, sim)
    assert states_visited(mission) == TO_TARGET + BACK
    assert sent(sim, Command.RELEASE) == 0
    assert np.linalg.norm(sim.position[:2] - LAUNCH) < 0.3


def test_open_the_claw_without_flying_back():
    mission, sim = make(return_after_landing=False)
    fly(mission, sim)
    assert states_visited(mission) == TO_TARGET + ['RELEASE', 'DONE']
    assert sim.gripper == GRIPPER_OPEN
    assert sent(sim, Command.ARM) == 0
    assert np.linalg.norm(sim.position[:2] - TARGET) < 0.3


def test_neither_is_a_plain_landing():
    mission, sim = make(release_after_landing=False, return_after_landing=False)
    fly(mission, sim)
    assert states_visited(mission) == TO_TARGET + ['DONE']
    assert not {Command.RELEASE, Command.ARM} & {c for _, c in sim.commands}


def test_test_endings_neither_open_the_claw_nor_fly_back():
    mission, sim = make(end='descend', hold_time=3.0)
    fly(mission, sim)
    assert states_visited(mission)[-3:] == ['HOLD', 'LAND', 'DONE']
    assert not {Command.RELEASE, Command.ARM} & {c for _, c in sim.commands}


def test_pilot_disarming_during_the_landing_never_opens_or_arms_again():
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300, until=lambda: mission.state == State.LAND and sim.height() < 0.3)
    sim.armed = False
    sim.disarm_reason = 2  # The pilot's disarm switch
    run(mission, sim, 20)
    assert mission.state == State.DONE
    assert any('not by PX4 after landing' in m for m in mission.messages)
    assert not {Command.RELEASE, Command.ARM} & {c for _, c in sim.commands}
    assert not sim.armed


def test_waits_for_the_status_before_using_the_claw():
    mission, sim = make()
    land_on_target(mission, sim)
    sim.status_known = False  # No VehicleStatus for a while
    run(mission, sim, 3)
    assert mission.state == State.LAND
    assert sent(sim, Command.RELEASE) == 0
    sim.status_known = True
    run(mission, sim, 300, until=lambda: mission.state == State.DONE)
    assert np.linalg.norm(sim.position[:2] - LAUNCH) < 0.3


def test_pilot_switching_modes_on_the_target_stops_it_arming_again():
    mission, sim = make()
    land_on_target(mission, sim)
    run(mission, sim, 0.2)
    assert mission.state == State.RELEASE
    sim.nav_state = NAV_STATE_POSCTL  # The pilot flips the mode switch while the claw opens
    run(mission, sim, 10)
    assert mission.state == State.OVERRIDDEN
    assert sent(sim, Command.ARM) == 0 and not sim.armed


def test_abort_on_the_way_back_returns_to_the_target():
    # PX4 sets home where it arms, so its RTL now goes to the target, not the launch point
    mission, sim = make()
    sim.armed = True
    run(mission, sim, 300,
        until=lambda: mission.state == State.TRANSIT and mission.leg == 'return')
    run(mission, sim, 2)
    assert mission.request_abort()[0]
    run(mission, sim, 120, until=lambda: mission.state == State.DONE)
    assert states_visited(mission)[-2:] == ['RTL', 'DONE']
    assert np.linalg.norm(sim.position[:2] - TARGET) < 0.5


def test_after_a_pickup_it_releases_the_box_then_flies_back():
    mission, sim = make(pickup=True)
    fly(mission, sim)
    assert states_visited(mission)[-6:] == ['RELEASE'] + BACK
    assert any('box released; arming again' in m for m in mission.messages)
    assert not sim.carrying
    assert np.linalg.norm(sim.box - TARGET) < 0.3
    assert np.linalg.norm(sim.position[:2] - LAUNCH) < 0.3
    assert sent(sim, Command.ARM) == 2  # On the box, then on the target
