"""
ids.launch.py
What:  Starts the IDS instances: /ids (v2) and, unless thesis:=false, /ids_thesis (dissertation
       design), each with its YAML file, and the replica that publishes the trusted reference.
       run_mode:=calibrate records a new calibration for both and exits when done.
Core:  _truthy
Shell: _stop_after, _nodes, generate_launch_description
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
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


def _stop_after(nodes):
    """
    Purpose:    Shuts the launch down once every given node has exited.
    Input:      nodes list of launch_ros Node actions.
    Output:     list of RegisterEventHandler actions.
    Complexity: O(nodes).
    Hazards:    None.
    """
    running = set(range(len(nodes)))

    def handler(index):
        """
        Purpose:    Builds the exit callback of one node.
        Input:      index int.
        Output:     callable for OnProcessExit.
        Complexity: O(1).
        Hazards:    None.
        """

        def on_exit(event, context):
            """
            Purpose:    Marks the node as exited and ends the launch after the last one.
            Input:      event ProcessExited; context LaunchContext (both unused).
            Output:     list of launch actions.
            Complexity: O(1).
            Hazards:    None.
            """
            running.discard(index)
            return [] if running else [EmitEvent(event=Shutdown(reason="calibration finished"))]

        return on_exit

    return [
        RegisterEventHandler(OnProcessExit(target_action=node, on_exit=handler(i)))
        for i, node in enumerate(nodes)
    ]


def _nodes(context):
    """
    Purpose:    Builds one IDS node per instance from the launch arguments; in calibrate mode each
                exits after saving its calibration and the launch then ends.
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
    handlers = []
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
    # The trajectory-generator replica rebuilds the trusted reference from the PLC monitor mirror.
    # Calibration needs that reference too. The alarm coil pauses the PLC program, so the replica
    # only writes it when asked to (pause_plc:=true, the halt test) and never while calibrating.
    pause_plc = _truthy(LaunchConfiguration("pause_plc").perform(context))
    if _truthy(LaunchConfiguration("replica").perform(context)):
        if mode == "calibrate":
            handlers = _stop_after(list(nodes))
        nodes.append(
            Node(
                package="ot_bridge",
                executable="ids_replica",
                name="ids_replica",
                parameters=[
                    {
                        "use_sim_time": True,
                        "plc_host": LaunchConfiguration("plc_host").perform(context),
                        "write_alarm_coil": pause_plc and mode != "calibrate",
                    }
                ],
                output="screen",
                emulate_tty=True,
            )
        )
    return nodes + handlers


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
            DeclareLaunchArgument("pause_plc", default_value="false"),
            DeclareLaunchArgument("plc_host", default_value="10.203.20.20"),
            OpaqueFunction(function=_nodes),
        ]
    )
