#!/bin/bash
# entrypoint.sh: every container command starts with ROS 2 Jazzy sourced, plus the workspace overlay once it is built.

set -e
source /opt/ros/jazzy/setup.bash
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
exec "$@"
