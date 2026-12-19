"""
ot_network.launch.py
What:  Launches the robot gateway that connects the robot to the PLC over Modbus.
Core:  none
Shell: generate_launch_description
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Purpose:    Declares the PLC host and scan period and starts the robot gateway with simulated
                time.
    Input:      None; launch arguments plc_host and scan_period (s).
    Output:     LaunchDescription.
    Complexity: O(1).
    Hazards:    None.
    """
    plc_host = LaunchConfiguration("plc_host")
    scan_period = LaunchConfiguration("scan_period")
    return LaunchDescription(
        [
            DeclareLaunchArgument("plc_host", default_value="10.203.10.66"),
            DeclareLaunchArgument("scan_period", default_value="0.01"),
            Node(
                package="ot_bridge",
                executable="robot_gateway",
                name="robot_gateway",
                output="screen",
                parameters=[
                    {"plc_host": plc_host, "scan_period": scan_period, "use_sim_time": True}
                ],
            ),
        ]
    )
