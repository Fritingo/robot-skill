#!/usr/bin/env bash
# Read-only diagnostics for a robot-infra v3 multi-tenant air-gap Pod
# (FastDDS 127.0.0.1 UDPv4-only, SUBNET, Rootless Docker, MoveIt 2, Isaac 8226, Blender MCP 9876).
# Usage: bash bridge_verification.sh
set -u

section() { printf '\n== %s ==\n' "$1"; }
show() { printf '%-34s %s\n' "$1" "${2:-<unset>}"; }

section "ROS 2 FastDDS & multi-tenant v3.0 environment"
show ROS_DISTRO "${ROS_DISTRO:-}"
show RMW_IMPLEMENTATION "${RMW_IMPLEMENTATION:-}"
show ROS_DOMAIN_ID "${ROS_DOMAIN_ID:-}"
show ROS_AUTOMATIC_DISCOVERY_RANGE "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}"
show ROS_FASTDDS_PROFILE "${ROS_FASTDDS_PROFILE:-localhost}"
show FASTRTPS_DEFAULT_PROFILES_FILE "${FASTRTPS_DEFAULT_PROFILES_FILE:-}"
show FASTDDS_DEFAULT_PROFILES_FILE "${FASTDDS_DEFAULT_PROFILES_FILE:-}"
show DOCKER_HOST "${DOCKER_HOST:-}"
show AMENT_PREFIX_PATH "${AMENT_PREFIX_PATH:+set}"

for xml in /etc/ros/fastdds-localhost.xml /etc/ros/fastdds-shm.xml /etc/containers/registries.conf; do
  if [ -f "$xml" ]; then
    echo "$xml: present"
  else
    echo "$xml: MISSING"
  fi
done
for ro_dir in /opt/isaac-assets /opt/robot-skills; do
  if [ -d "$ro_dir" ]; then
    echo "$ro_dir: present"
  else
    echo "$ro_dir: MISSING"
  fi
done

section "outer <-> inner Rootless Docker (UDPv4 --network=host)"
if command -v docker >/dev/null 2>&1; then
  docker version --format '{{.Server.Version}}' 2>/dev/null \
    || docker info --format '{{.Version.Version}}' 2>/dev/null \
    || docker --version 2>&1 | head -n 3 || true
else
  echo "docker CLI not found"
fi

section "MoveIt 2 (MoveItPy / ldd)"
if command -v python3 >/dev/null 2>&1; then
  python3 -c "import moveit.planning; print('MoveItPy: ok')" 2>&1 || echo "MoveItPy: not importable in current env"
fi
if command -v ros2 >/dev/null 2>&1; then
  ros2 pkg prefix moveit_resources_panda_moveit_config 2>&1 || true
fi

section "listening ports (8226 isaac, 9876 blender-mcp)"
if command -v ss >/dev/null 2>&1; then
  ss -tln 2>/dev/null | grep -E ':(8226|9876)\b' || echo "none of 8226/9876 are listening"
fi

section "graph (bounded)"
if command -v ros2 >/dev/null 2>&1; then
  timeout 5 ros2 node list 2>&1 | head -n 40
  timeout 5 ros2 topic list -t 2>&1 | head -n 60
else
  echo "ros2 not on PATH; run: source /opt/ros/jazzy/setup.bash"
fi
