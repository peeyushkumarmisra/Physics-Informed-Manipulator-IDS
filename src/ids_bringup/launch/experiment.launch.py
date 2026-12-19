"""
experiment.launch.py
What:  Launches one experiment run in the robot container: prepares the run folder, publishes
       run.yaml for the cell agents, starts the simulation, the bag recorder, the monitor bridge
       and the run supervisor, and shuts down when the supervisor ends.
Core:  _truthy
Shell: _run, generate_launch_description
"""

from datetime import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ids_bringup import cell
from ids_bringup.campaign import load_campaign, resolve
from ids_bringup.runs import BAG_TOPICS, prepare_run


def _truthy(value):
    """
    Purpose:    Reads a launch argument as a boolean.
    Input:      value str.
    Output:     bool, true for 1, true, yes or on.
    Complexity: O(1).
    Hazards:    None.
    """
    return value.strip().lower() in ("1", "true", "yes", "on")


def _run(context):
    """
    Purpose:    Builds the run's actions once the launch arguments are known.
    Input:      context launch LaunchContext.
    Output:     list of launch actions.
    Complexity: O(scenario size).
    Hazards:    RuntimeError when a required cell agent has no recent heartbeat; ValueError for
                unknown scenarios.
    """

    def arg(name):
        """
        Purpose:    Reads one launch argument as a string.
        Input:      name str.
        Output:     str.
        Complexity: O(1).
        Hazards:    None.
        """
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory("ids_bringup")
    campaign = load_campaign(arg("campaign") or os.path.join(share, "config", "campaign.yaml"))
    scenario = resolve(campaign, arg("scenario"), int(arg("seed")))
    cell_dir = arg("cell_dir")
    if _truthy(arg("require_agents")):
        missing = cell.missing_agents(cell_dir, scenario)
        if missing:
            raise RuntimeError(
                "no cell_agent heartbeat from "
                + ", ".join(missing)
                + ": start "
                + " and ".join(
                    f'"ros2 run ids_bringup cell_agent {r}" in the {r} container' for r in missing
                )
            )
    files = prepare_run(
        arg("output_dir"),
        scenario,
        os.path.join(get_package_share_directory("iiwa_sim"), "config", "controllers.yaml"),
        _truthy(arg("halt_on_alarm")),
        datetime.now(),
    )
    run_id = os.path.basename(files.directory)
    monitor_domain = int(arg("monitor_domain"))
    roles = cell.roles_for(scenario, monitor_domain)
    wires = cell.wiring(scenario, _truthy(arg("halt_on_alarm")))
    planner = scenario["planner"]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
        launch_arguments={
            "friction_profile": scenario["friction_profile"],
            "controllers_file": files.controllers_file,
            "payload_mass": str(float(planner["payload_mass"])),
            "gui": arg("gui"),
        }.items(),
    )
    record = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "record",
            "--storage",
            "mcap",
            "--use-sim-time",
            "-o",
            files.bag_directory,
            "--topics",
            *BAG_TOPICS,
        ],
        output="log",
    )
    bridge = Node(
        package="ids_bringup",
        executable="monitor_bridge",
        name="monitor_bridge",
        parameters=[
            {
                "config_file": os.path.join(share, "config", "monitor_bridge.yaml"),
                "monitor_domain": monitor_domain,
            }
        ],
        output="screen",
        emulate_tty=True,
    )
    attacker_role = roles["attacker"]["role"]
    # The robot gateway reaches the PLC directly, unless an on-path MitM redirects it through the
    # attacker's proxy. It self-gates on the sim clock and the gripper, so it can start now.
    proxy_host = os.environ.get("PLC_HOST", "10.203.10.66")
    plc_host = proxy_host if attacker_role == "mitm" else "10.203.10.20"
    gateway = Node(
        package="ot_bridge",
        executable="robot_gateway",
        name="robot_gateway",
        parameters=[
            {
                "use_sim_time": True,
                "plc_host": plc_host,
                "payload_mass": float(planner["payload_mass"]),
                "seat_parts": bool(planner.get("seat_parts", True)),
            }
        ],
        output="screen",
        emulate_tty=True,
    )
    supervisor = Node(
        package="ids_bringup",
        executable="run_supervisor",
        name="run_supervisor",
        parameters=[
            {
                "use_sim_time": True,
                "duration": float(scenario["duration"]),
                "summary_file": files.summary_file,
            }
        ],
        output="screen",
        emulate_tty=True,
    )
    cell.publish_run(cell_dir, run_id, scenario, roles)

    def close(context):
        """
        Purpose:    Marks the run finished for the cell agents when the launch shuts down.
        Input:      context launch LaunchContext (unused).
        Output:     list with one LogInfo action.
        Complexity: O(1).
        Hazards:    None.
        """
        cell.close_run(cell_dir, run_id)
        return [LogInfo(msg=f"run {run_id} closed for the cell agents")]

    attacker = roles["attacker"]
    return [
        LogInfo(msg=f"run {scenario['name']} seed {scenario['seed']} -> {files.directory}"),
        LogInfo(
            msg=f"controller follows {wires['reference_topic']}; gateway -> PLC at {plc_host}; "
            f"attacker {attacker['role']} ({attacker['credentials']}); halt on alarm "
            f"{wires['halt_on_alarm']}"
        ),
        sim,
        gateway,
        record,
        bridge,
        supervisor,
        RegisterEventHandler(
            OnProcessExit(
                target_action=supervisor,
                on_exit=[EmitEvent(event=Shutdown(reason="run finished"))],
            )
        ),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=close)])),
    ]


def generate_launch_description():
    """
    Purpose:    Declares the experiment's launch arguments.
    Input:      None.
    Output:     LaunchDescription.
    Complexity: O(1).
    Hazards:    None.
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument("scenario", default_value="smoke"),
            DeclareLaunchArgument("seed", default_value="1"),
            DeclareLaunchArgument("campaign", default_value=""),
            DeclareLaunchArgument("output_dir", default_value="/ws/data/runs"),
            DeclareLaunchArgument("cell_dir", default_value=cell.CELL_DIR),
            DeclareLaunchArgument("monitor_domain", default_value=str(cell.MONITOR_DOMAIN)),
            DeclareLaunchArgument("require_agents", default_value="true"),
            DeclareLaunchArgument("gui", default_value="false"),
            DeclareLaunchArgument("halt_on_alarm", default_value="false"),
            OpaqueFunction(function=_run),
        ]
    )
