#!/usr/bin/env bash
# Run a command in the robot's container, on the sim's ROS network: ros.sh ros2 topic list
repo="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
exec "$repo/amr" run env ROS_DOMAIN_ID=37 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  FASTDDS_BUILTIN_TRANSPORTS=UDPv4 "$@"
