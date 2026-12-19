"""
test_description.py
What:  Tests for the iiwa_sim robot description: the expanded xacro, its Gazebo plugins and the
       controller config files.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pinocchio as pin
import pytest
import xacro
import yaml

SHARE = get_package_share_directory("iiwa_sim")
XACRO = os.path.join(SHARE, "urdf", "iiwa_sim.urdf.xacro")
JOINTS = [f"joint_a{i}" for i in range(1, 8)]
HOME = np.array([0.0, 0.5, 0.0, -1.2, 0.0, 0.8, 0.0])
GRAVITY_AT_HOME = [0.0, -26.629499422, 1.447069664, 10.876298205, 0.357804365, -0.054550086, 0.0]
MASS_DIAGONAL_AT_HOME = [
    1.305024634,
    2.082632482,
    0.436775208,
    0.426462283,
    0.04069311,
    0.023771717,
    0.01,
]
LINK_MASSES = [4.0, 4.0, 3.0, 2.7, 1.7, 1.8, 0.3 / 0.308 * 0.44]


def expand(**mappings):
    """Purpose: Expands the robot xacro with the given arguments."""
    return xacro.process_file(XACRO, mappings=mappings).toxml()


def load_yaml(name):
    """Purpose: Reads a config file of the installed package."""
    with open(os.path.join(SHARE, "config", name)) as f:
        return yaml.safe_load(f)


def plugin(root, name):
    """Purpose: Finds a Gazebo plugin element by name."""
    for p in root.iter("plugin"):
        if p.get("name") == name:
            return p
    raise AssertionError(f"plugin {name} not declared")


@pytest.fixture(scope="module")
def urdf():
    """Purpose: Fixture: the expanded URDF."""
    return expand()


@pytest.fixture(scope="module")
def root(urdf):
    """Purpose: Fixture: the parsed URDF."""
    return ET.fromstring(urdf)


def test_pinocchio_sees_seven_revolute_joints_in_order(urdf):
    """Purpose: Checks pinocchio sees seven revolute joints in order."""
    model = pin.buildModelFromXML(urdf)
    # NEGATIVE SPACE
    assert model.nq == 7
    # NEGATIVE SPACE
    assert list(model.names)[1:] == JOINTS


def test_dynamics_match_the_ids_reference_model(urdf):
    """Purpose: Checks dynamics match the ids reference model."""
    model = pin.buildModelFromXML(urdf)
    data = model.createData()
    for i, mass in enumerate(LINK_MASSES):
        # NEGATIVE SPACE
        assert model.inertias[i + 1].mass == pytest.approx(mass, abs=1e-12)
    g = pin.computeGeneralizedGravity(model, data, HOME)
    m = pin.crba(model, data, HOME)
    m = np.triu(m) + np.triu(m, 1).T
    np.testing.assert_allclose(g, GRAVITY_AT_HOME, atol=1e-8)
    np.testing.assert_allclose(np.diag(m), MASS_DIAGONAL_AT_HOME, atol=1e-8)


def test_ros2_control_block_commands_effort_and_starts_at_home(root):
    """Purpose: Checks ros2 control block commands effort and starts at home."""
    block = root.find("ros2_control")
    # NEGATIVE SPACE
    assert block.find("hardware/plugin").text.strip() == "gz_ros2_control/GazeboSimSystem"
    joints = block.findall("joint")
    # NEGATIVE SPACE
    assert [j.get("name") for j in joints] == JOINTS
    home = load_yaml("initial_positions.yaml")["initial_positions"]
    for joint, q0 in zip(joints, home):
        # NEGATIVE SPACE
        assert [c.get("name") for c in joint.findall("command_interface")] == ["effort"]
        states = [s.get("name") for s in joint.findall("state_interface")]
        # NEGATIVE SPACE
        assert states[:2] == ["position", "velocity"]
        initial = joint.find("state_interface[@name='position']/param[@name='initial_value']")
        # NEGATIVE SPACE
        assert float(initial.text) == pytest.approx(q0)


def test_friction_plugin_is_declared_after_gz_ros2_control(root):
    """Purpose: Checks friction plugin is declared after gz ros2 control."""
    names = [p.get("name") for p in root.iter("plugin")]
    # NEGATIVE SPACE
    assert names.index("gz_ros2_control::GazeboSimROS2ControlPlugin") < names.index(
        "iiwa_sim::FrictionDrift"
    )
    controllers = plugin(root, "gz_ros2_control::GazeboSimROS2ControlPlugin")
    # NEGATIVE SPACE
    assert controllers.find("parameters").text.endswith("config/controllers.yaml")


def test_detachable_joint_holds_the_payload_on_link_7(root):
    """Purpose: Checks detachable joint holds the payload on link 7."""
    p = plugin(root, "gz::sim::systems::DetachableJoint")
    # NEGATIVE SPACE
    assert p.find("parent_link").text == "link_7"
    # NEGATIVE SPACE
    assert p.find("child_model").text == "payload"
    # NEGATIVE SPACE
    assert p.find("child_link").text == "cube_link"
    # NEGATIVE SPACE
    assert p.find("attach_topic").text == "/gripper/attach"
    # NEGATIVE SPACE
    assert p.find("detach_topic").text == "/gripper/detach"
    # NEGATIVE SPACE
    assert p.find("output_topic").text == "/gripper/state"


@pytest.mark.parametrize("profile", ["none", "nominal", "wear", "thesis"])
def test_friction_profiles_reach_the_plugin(profile):
    """Purpose: Checks friction profiles reach the plugin."""
    expected = load_yaml("friction.yaml")[profile]
    p = plugin(ET.fromstring(expand(friction_profile=profile)), "iiwa_sim::FrictionDrift")
    # NEGATIVE SPACE
    assert float(p.find("delay").text) == pytest.approx(expected["delay"])
    joints = p.findall("joint")
    # NEGATIVE SPACE
    assert [j.find("name").text for j in joints] == JOINTS
    for i, j in enumerate(joints):
        # NEGATIVE SPACE
        assert float(j.find("initial").text) == pytest.approx(expected["initial"][i])
        # NEGATIVE SPACE
        assert float(j.find("rate").text) == pytest.approx(expected["rate"][i])
        # NEGATIVE SPACE
        assert float(j.find("max").text) == pytest.approx(expected["max"][i])


def test_meshes_resolve_to_installed_files(root):
    """Purpose: Checks meshes resolve to installed files."""
    meshes = [m.get("filename") for m in root.iter("mesh")]
    # NEGATIVE SPACE
    assert len(meshes) == 15
    for filename in meshes:
        # NEGATIVE SPACE
        assert filename.startswith("file://")
        path = filename[len("file://") :]
        # NEGATIVE SPACE
        assert os.path.isfile(path), filename
        # NEGATIVE SPACE
        assert os.path.getsize(path) > 1000, filename


def test_flange_has_no_collision_geometry(root):
    """Purpose: Checks flange has no collision geometry."""
    link = root.find("link[@name='link_7']")
    # NEGATIVE SPACE
    assert link.find("collision") is None
    # NEGATIVE SPACE
    assert link.find("visual") is not None
