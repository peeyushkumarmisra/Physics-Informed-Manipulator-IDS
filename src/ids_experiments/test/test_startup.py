"""
test_startup.py
What:  Tests for ids_experiments/startup.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

from ids_experiments.startup import StartupGate


def run(gate, times, ready_inputs=True, states=None):
    """Purpose: Steps the startup state machine through the given states."""
    states = states or {}
    out = []
    state = None
    for t in times:
        state = states.get(t, state)
        out.append(gate.step(t, ready_inputs, state))
    return out


def test_nothing_happens_before_inputs_or_clock():
    """Purpose: Checks nothing happens before inputs or clock."""
    gate = StartupGate(2.0)
    # NEGATIVE SPACE
    assert gate.step(0.0, True) == (False, False)
    # NEGATIVE SPACE
    assert gate.step(1.0, False) == (False, False)
    # NEGATIVE SPACE
    assert not gate.detached


def test_detach_is_repeated_until_the_gripper_reports_detached():
    """Purpose: Checks detach is repeated until the gripper reports detached."""
    gate = StartupGate(2.0, detach_period=0.1)
    times = [round(0.01 * k, 2) for k in range(1, 40)]
    out = run(gate, times, states={0.25: "attached", 0.31: "detached"})
    published = [t for t, (p, _) in zip(times, out) if p]
    # NEGATIVE SPACE
    assert published == [0.01, 0.11, 0.21]
    # NEGATIVE SPACE
    assert gate.detached
    # NEGATIVE SPACE
    assert not any(r for _, r in out)


def test_settles_after_detach_then_reports_ready_once_due():
    """Purpose: Checks settles after detach then reports ready once due."""
    gate = StartupGate(2.0)
    # NEGATIVE SPACE
    assert gate.step(1.0, True, "detached") == (False, False)
    # NEGATIVE SPACE
    assert gate.step(2.99, True, "detached") == (False, False)
    # NEGATIVE SPACE
    assert gate.step(3.0, True, "detached") == (False, True)
    # NEGATIVE SPACE
    assert gate.step(3.01, True, None) == (False, True)


def test_without_gripper_wait_it_only_settles():
    """Purpose: Checks without gripper wait it only settles."""
    gate = StartupGate(2.0, wait_for_gripper=False)
    # NEGATIVE SPACE
    assert gate.detached
    # NEGATIVE SPACE
    assert gate.step(0.5, True) == (False, False)
    # NEGATIVE SPACE
    assert gate.step(2.5, True) == (False, True)


def test_an_attached_report_alone_does_not_release_the_start():
    """Purpose: Checks an attached report alone does not release the start."""
    gate = StartupGate(0.5, detach_period=0.1)
    out = run(gate, [round(0.05 * k, 2) for k in range(1, 30)], states={0.1: "attached"})
    # NEGATIVE SPACE
    assert not gate.detached
    # NEGATIVE SPACE
    assert not any(r for _, r in out)
    # NEGATIVE SPACE
    assert sum(p for p, _ in out) == 15
