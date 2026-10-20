from drone_control.state_machine import MissionFSM, Observation, State, Thresholds


def run(fsm, *obs):
    for o in obs:
        fsm.step(o)
    return fsm.state


def test_land_mode_happy_path():
    fsm = MissionFSM(Thresholds(mode='land', align_hold_time=0.5)); fsm.start(0.0)
    assert run(fsm, Observation(0.1, True, 0.0, 3.0, 0.02)) == State.APPROACH
    assert run(fsm, Observation(0.2, True, 0.0, 0.3, 0.02)) == State.ALIGN
    assert run(fsm, Observation(0.3, True, 0.0, 0.05, 0.02)) == State.ALIGN
    assert run(fsm, Observation(0.9, True, 0.0, 0.05, 0.02)) == State.DESCEND
    assert run(fsm, Observation(2.0, True, 0.0, 0.05, 0.02, height=0.5)) == State.DESCEND
    assert run(fsm, Observation(3.0, False, 1.5, 0.08, 0.05, height=0.3)) == State.DESCEND  # blind but trusted
    assert run(fsm, Observation(3.5, False, 2.0, 0.08, 0.05, height=0.2)) == State.TOUCHDOWN
    assert run(fsm, Observation(3.6, False, 2.1, 0.08, 0.05, height=0.1)) == State.DONE
    assert fsm.land_commanded and not fsm.release_commanded


def test_descend_drift_realigns():
    fsm = MissionFSM(Thresholds(mode='land', align_hold_time=0.0)); fsm.start(0.0)
    run(fsm, Observation(0.1, True, 0.0, 3.0, 0.02), Observation(0.2, True, 0.0, 0.3, 0.02),
        Observation(0.3, True, 0.0, 0.05, 0.02))
    assert fsm.state == State.DESCEND
    assert run(fsm, Observation(0.5, True, 0.0, 0.4, 0.02, height=0.9)) == State.ALIGN


def test_release_mode_path():
    fsm = MissionFSM(Thresholds(mode='release', align_hold_time=0.0, retreat_time=1.0)); fsm.start(0.0)
    run(fsm, Observation(0.1, True, 0.0, 3.0, 0.02), Observation(0.2, True, 0.0, 0.3, 0.02),
        Observation(0.3, True, 0.0, 0.05, 0.02))
    assert fsm.state == State.RELEASE
    assert run(fsm, Observation(0.4, True, 0.0, 0.05, 0.02)) == State.RETREAT and fsm.release_commanded
    assert run(fsm, Observation(1.6, True, 0.0, 0.05, 0.02)) == State.LAND
    assert run(fsm, Observation(1.7, True, 0.0, 0.05, 0.02)) == State.DONE and fsm.land_commanded


def test_uncertainty_gate_blocks_commit():
    fsm = MissionFSM(Thresholds(align_hold_time=0.5, commit_std_max=0.05)); fsm.start(0.0)
    run(fsm, Observation(0.1, True, 0.0, 3.0, 0.02), Observation(0.2, True, 0.0, 0.3, 0.02))
    for i in range(15):
        run(fsm, Observation(0.3 + i * 0.1, False, i * 0.1, 0.05, 0.2))
    assert fsm.state == State.ALIGN


def test_lost_target_returns_to_search_and_aborts_eventually():
    fsm = MissionFSM(Thresholds(lost_timeout=1.0, abort_timeout=5.0)); fsm.start(0.0)
    run(fsm, Observation(0.1, True, 0.0, 3.0, 0.02))
    assert run(fsm, Observation(2.0, False, 1.5, 3.0, 0.5)) == State.SEARCH
    assert run(fsm, Observation(7.0, False, 6.0, 3.0, 0.5)) == State.ABORT and fsm.land_commanded
