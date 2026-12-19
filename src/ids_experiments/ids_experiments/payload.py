"""
payload.py
What:  The workpiece the robot carries: a cube whose mass and inertia must match the payload the
       controller and the IDS assume (iiwa_control_law defaultPayload).
Core:  cube_inertia, payload_sdf
Shell: none
"""

from testbed_params import load

PAYLOAD = load("common", "payload")

CUBE_SIZE = PAYLOAD.size_m


def cube_inertia(mass, size=CUBE_SIZE):
    """
    Purpose:    Gives the cube's moment of inertia about each axis, I = m * s^2 / 6.
    Input:      mass float kg; size float m, edge length.
    Output:     float kg*m^2.
    Complexity: O(1).
    Hazards:    No check for negative mass or size.
    """
    return mass * 2.0 * size * size / 12.0


def payload_sdf(mass, name="payload", link="cube_link", size=CUBE_SIZE):
    """
    Purpose:    Builds the SDF model of the payload that Gazebo spawns once at start-up.
    Input:      mass float kg; name str, model name; link str, link name; size float m.
    Output:     str, a complete SDF document.
    Complexity: O(1).
    Hazards:    Names are inserted unescaped; they must be valid XML attribute values.
    """
    inertia = cube_inertia(mass, size)
    box = f"<geometry><box><size>{size} {size} {size}</size></box></geometry>"
    return (
        f"<?xml version='1.0'?><sdf version='1.9'><model name='{name}'>"
        f"<link name='{link}'><inertial><mass>{mass:.6f}</mass><inertia>"
        f"<ixx>{inertia:.9f}</ixx><iyy>{inertia:.9f}</iyy><izz>{inertia:.9f}</izz>"
        f"<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>"
        f"<collision name='collision'>{box}<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2>"
        f"</ode></friction></surface></collision>"
        f"<visual name='visual'>{box}<material><ambient>0.8 0.1 0.1 1</ambient>"
        f"<diffuse>0.8 0.1 0.1 1</diffuse></material></visual>"
        f"</link></model></sdf>"
    )
