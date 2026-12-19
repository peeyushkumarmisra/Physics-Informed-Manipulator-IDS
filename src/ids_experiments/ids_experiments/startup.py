"""
startup.py
What:  Safe start of the planner. Gazebo's gripper attaches the payload as soon as it exists and
       drops a detach that arrives too early (B16), so the gate repeats the detach until the
       gripper reports "detached", then waits a settle time before the program may start.
Core:  StartupGate.step
Shell: none
"""

from testbed_params import load

PARAMS = load("ids_experiments", "startup")
NUMERICS = load("common", "numerics")


class StartupGate:
    """Decides, tick by tick, when to send a detach and when the planner may start."""

    def __init__(self, settle_time, detach_period=PARAMS.detach_period_s, wait_for_gripper=True):
        """
        Purpose:    Sets the settle time, the detach repeat period and whether to wait for the
                    gripper at all.
        Input:      settle_time float s; detach_period float s; wait_for_gripper bool.
        Output:     None.
        Complexity: O(1).
        Hazards:    With wait_for_gripper False the gate never sends a detach.
        """
        self._settle_time = settle_time
        self._detach_period = detach_period
        self._detached = not wait_for_gripper
        self._next_detach = None
        self._ready_at = None

    @property
    def detached(self):
        """
        Purpose:    Tells whether the gripper has confirmed the detach.
        Input:      None.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._detached

    def step(self, t, inputs_ready, gripper_state=None):
        """
        Purpose:    Advances the gate by one tick.
        Input:      t float s; inputs_ready bool, all inputs seen; gripper_state str or None, last
                    reported gripper state.
        Output:     (send_detach bool, may_start bool).
        Complexity: O(1).
        Hazards:    Does nothing until inputs are ready and t > 0; uses a small epsilon on time
                    comparisons.
        """
        if not inputs_ready or t <= 0.0:
            return False, False
        publish = False
        if not self._detached:
            if gripper_state == "detached":
                self._detached = True
            elif self._next_detach is None or t >= self._next_detach - NUMERICS.eps:
                self._next_detach = t + self._detach_period
                publish = True
        if self._detached and self._ready_at is None:
            self._ready_at = t + self._settle_time
        return publish, self._ready_at is not None and t >= self._ready_at - NUMERICS.eps
