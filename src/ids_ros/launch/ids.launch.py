"""
ids.launch.py
What:  Starts the IDS instances: /ids (v2) and, unless thesis:=false, /ids_thesis (dissertation
       design), each with its YAML file. run_mode:=calibrate records a new calibration for both and
       exits when done.
Core:  _truthy
Shell: _nodes, generate_launch_description
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

INSTANCES = (("ids", "ids.yaml"), ("ids_thesis", "ids_thesis.yaml"))


def _truthy(value):
    """
    Purpose:    Reads a launch argument as a boolean.
    Input:      value str.
    Output:     bool, true for 1, true, yes or on.
    Complexity: O(1).
    Hazards:    None.
    """
    return value.strip().lower() in ("1", "true", "yes", "on")


def _nodes(context):
    """
    Purpose:    Builds one IDS node per instance from the launch arguments; in calibrate mode each
                exits after saving its calibration.
    Input:      context launch LaunchContext.
    Output:     list of launch_ros Node actions.
    Complexity: O(instances).
    Hazards:    None.
    """
    config = os.path.join(get_package_share_directory("ids_ros"), "config")
    mode = LaunchConfiguration("run_mode").perform(context)
    thesis = _truthy(LaunchConfiguration("thesis").perform(context))
    overrides = {"run_mode": mode, "exit_after_calibration": mode == "calibrate"}
    nodes = []
    for namespace, config_file in INSTANCES:
        if namespace == "ids_thesis" and not thesis:
            continue
        nodes.append(
            Node(
                package="ids_ros",
                executable="ids_node",
                name="ids_node",
                namespace=namespace,
                parameters=[os.path.join(config, config_file), overrides],
                output="screen",
                emulate_tty=True,
            )
        )
    # The trajectory-generator replica rebuilds the trusted reference from the PLC monitor mirror
    # and writes the IDS alarm coil; it is not started in calibrate mode.
    if _truthy(LaunchConfiguration("replica").perform(context)) and mode != "calibrate":
        nodes.append(
            Node(
                package="ot_bridge",
                executable="ids_replica",
                name="ids_replica",
                parameters=[
                    {
                        "use_sim_time": True,
                        "plc_host": LaunchConfiguration("plc_host").perform(context),
                        "write_alarm_coil": True,
                    }
                ],
                output="screen",
                emulate_tty=True,
            )
        )
    return nodes


def generate_launch_description():
    """
    Purpose:    Declares run_mode (armed or calibrate) and thesis (true or false).
    Input:      None.
    Output:     LaunchDescription.
    Complexity: O(1).
    Hazards:    None.
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "run_mode", default_value="armed", choices=["armed", "calibrate"]
            ),
            DeclareLaunchArgument("thesis", default_value="true"),
            DeclareLaunchArgument("replica", default_value="true"),
            DeclareLaunchArgument("plc_host", default_value="10.203.20.20"),
            OpaqueFunction(function=_nodes),
        ]
    )
