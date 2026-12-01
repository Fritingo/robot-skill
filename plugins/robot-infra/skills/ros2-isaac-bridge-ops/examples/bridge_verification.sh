#!/usr/bin/env bash
# Read-only diagnostics for a robot-infra v6 Pod (FastDDS + CycloneDDS + Blender MCP 9876 + Isaac 8226).
# Usage: bash bridge_verification.sh
set -u

section() { printf '\n== %s ==\n' "$1"; }
show() { printf '%-34s %s\n' "$1" "${2:-<unset>}"; }

section "ROS environment"
show ROS_DISTRO "${ROS_DISTRO:-}"
show RMW_IMPLEMENTATION "${RMW_IMPLEMENTATION:-}"
show ROS_DOMAIN_ID "${ROS_DOMAIN_ID:-}"
show ROS_AUTOMATIC_DISCOVERY_RANGE "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}"
show FASTRTPS_DEFAULT_PROFILES_FILE "${FASTRTPS_DEFAULT_PROFILES_FILE:-}"
show FASTDDS_DEFAULT_PROFILES_FILE "${FASTDDS_DEFAULT_PROFILES_FILE:-}"
show CYCLONEDDS_URI "${CYCLONEDDS_URI:-}"
show AMENT_PREFIX_PATH "${AMENT_PREFIX_PATH:+set}"
show ROS_BRIDGE_HUB_ENDPOINT "${ROS_BRIDGE_HUB_ENDPOINT:+set}"
show ROS_BRIDGE_HUB_WSS_URL "${ROS_BRIDGE_HUB_WSS_URL:+set}"

for xml in /etc/ros/fastdds.xml /etc/ros/cyclonedds.xml; do
  if [ -f "$xml" ]; then
    echo "$xml: present"
  else
    echo "$xml: MISSING"
  fi
done

section "ros-bridge"
if command -v ros-bridge >/dev/null 2>&1; then
  ros-bridge status 2>&1 | sed -e 's/\(:\/\/[^:/@ ]*:\)[^@ ]*@/\1***@/'
else
  echo "ros-bridge not found (not a robot-infra Pod?)"
fi

section "supervisord"
if command -v supervisorctl >/dev/null 2>&1; then
  supervisorctl status 2>&1 || true
else
  echo "supervisorctl not found"
fi

section "listening ports (7447 router, 7448 wss, 7449 tunnel, 8226 isaac, 9876 blender-mcp)"
if command -v ss >/dev/null 2>&1; then
  ss -tln 2>/dev/null | grep -E ':(7447|7448|7449|8226|9876)\b' || echo "none of the ports are listening"
fi

section "mig-podman dry run (prints podman command, runs nothing)"
if command -v mig-podman >/dev/null 2>&1; then
  MIG_PODMAN_DRY_RUN=1 mig-podman run --rm ubuntu:24.04 true 2>&1 | cut -c1-600
else
  echo "mig-podman not found"
fi

section "shared memory"
df -h /dev/shm 2>/dev/null || true
ls /dev/shm 2>/dev/null | grep -c '^carb-' | sed 's/^/stale carb-* entries: /'

section "graph (bounded)"
if command -v ros2 >/dev/null 2>&1; then
  timeout 5 ros2 node list 2>&1 | head -n 40
  timeout 5 ros2 topic list -t 2>&1 | head -n 60
else
  echo "ros2 not on PATH; run: source /opt/ros/jazzy/setup.bash"
fi
