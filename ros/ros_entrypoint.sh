#!/bin/bash
set -e

# Setup the ROS 2 environment and the Minibot overlay
source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$OVERLAY_WS/install/setup.bash"
exec "$@"
