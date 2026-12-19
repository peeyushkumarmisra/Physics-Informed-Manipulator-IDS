"""
kinematics.py
What:  Inverse kinematics for the station poses with ikpy on the robot's own description. Each
       solve is seeded with the previous solution so the arm takes the same continuous branch every
       run; the tool always points straight down.
Core:  Kinematics.forward, Kinematics.inverse, Kinematics.chain, station_targets
Shell: Kinematics.__init__ (writes the URDF to a temporary file for ikpy)
"""

import os
import tempfile
import warnings

import ikpy.chain
import numpy as np
from testbed_params import load

PARAMS = load("ids_experiments", "kinematics")
ROBOT = load("common", "robot")

JOINTS = [f"joint_a{i}" for i in range(1, ROBOT.dof + 1)]
DOWN = np.array(PARAMS.tool_axis_down)


class IkError(RuntimeError):
    """
    Raised when a pose cannot be reached accurately: better to stop than to stream a wrong program.
    """

    pass


class Kinematics:
    """Forward and inverse kinematics of joint_a1..a7 from a URDF string."""

    def __init__(
        self,
        urdf,
        position_tolerance=PARAMS.position_tolerance_m,
        axis_tolerance=PARAMS.axis_tolerance,
    ):
        """
        Purpose:    Builds the ikpy chain with only the seven arm joints active.
        Input:      urdf str; position_tolerance float m; axis_tolerance float, allowed tool-axis
                    error (unit vector norm).
        Output:     None.
        Complexity: O(links) time and memory.
        Hazards:    IkError if a joint is missing from the chain; ikpy warnings are silenced.
        """
        fd, path = tempfile.mkstemp(suffix=".urdf")
        try:
            with os.fdopen(fd, "w") as f:
                f.write(urdf)
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                chain = ikpy.chain.Chain.from_urdf_file(path, base_elements=["world"])
        finally:
            os.remove(path)
        names = [link.name for link in chain.links]
        missing = [j for j in JOINTS if j not in names]
        if missing:
            raise IkError(f"joints missing from the kinematic chain: {missing}")
        self._index = [names.index(j) for j in JOINTS]
        mask = [True if i in self._index else 0.0 for i in range(len(chain.links))]
        self._chain = ikpy.chain.Chain(chain.links, active_links_mask=mask, name="iiwa")
        self._size = len(chain.links)
        self._position_tolerance = position_tolerance
        self._axis_tolerance = axis_tolerance

    def _full(self, q):
        """
        Purpose:    Expands seven joint angles to the full ikpy link vector.
        Input:      q (7,) float rad.
        Output:     (links,) float rad with zeros on fixed links.
        Complexity: O(links).
        Hazards:    None.
        """
        full = np.zeros(self._size)
        full[self._index] = q
        return full

    def forward(self, q):
        """
        Purpose:    Gives the tool frame for a joint position.
        Input:      q (7,) float rad.
        Output:     (4, 4) float homogeneous transform, metres.
        Complexity: O(links).
        Hazards:    None.
        """
        return self._chain.forward_kinematics(self._full(q))

    def inverse(self, position, seed):
        """
        Purpose:    Solves for a tool position with the tool axis pointing down, then checks the
                    result.
        Input:      position (3,) float m; seed (7,) float rad, start of the search.
        Output:     (7,) float rad.
        Complexity: Iterative solve; O(links) per iteration.
        Hazards:    IkError when the position or axis error is above its tolerance.
        """
        target = np.asarray(position, dtype=float)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            full = self._chain.inverse_kinematics(
                target_position=target,
                target_orientation=DOWN,
                orientation_mode="Z",
                initial_position=self._full(seed),
            )
        q = np.asarray(full)[self._index]
        frame = self.forward(q)
        position_error = float(np.linalg.norm(frame[:3, 3] - target))
        axis_error = float(np.linalg.norm(frame[:3, 2] - DOWN))
        if position_error > self._position_tolerance or axis_error > self._axis_tolerance:
            raise IkError(
                f"IK for {target.tolist()} missed by {position_error:.4f} m, "
                f"tool axis error {axis_error:.4f}"
            )
        return q

    def chain(self, targets, seed):
        """
        Purpose:    Solves a list of targets, each seeded with the previous solution, so the
                    program is repeatable.
        Input:      targets list of (name str, position (3,) m); seed (7,) float rad.
        Output:     dict name -> (7,) float rad.
        Complexity: O(targets) solves.
        Hazards:    IkError on the first unreachable target.
        """
        solutions = {}
        q = np.asarray(seed, dtype=float)
        for name, position in targets:
            q = self.inverse(position, q)
            solutions[name] = q
        return solutions


def station_targets(prefix, xy, hover_height, grab_height, drop_height):
    """
    Purpose:    Lists the hover, grab and drop positions above one station.
    Input:      prefix str; xy (2,) float m; hover_height, grab_height, drop_height float m.
    Output:     list of three (name, (x, y, z)) tuples.
    Complexity: O(1).
    Hazards:    None.
    """
    x, y = xy
    return [
        (f"{prefix}_hover", (x, y, hover_height)),
        (f"{prefix}_grab", (x, y, grab_height)),
        (f"{prefix}_drop", (x, y, drop_height)),
    ]
