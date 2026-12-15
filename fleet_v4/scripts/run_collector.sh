#!/usr/bin/env bash
# Starts fleet_v4 on this Pi after stopping any collector_node (fleet, fleetV2, fleet_v3 or fleet_v4)
# that still holds port 8081 and the /<robot>/plan topic.
#
# Usage on the Pi:
#   bash ~/Tri-State-Area/fleet_v4/scripts/run_collector.sh <phineas|ferb> [launch args]
# Example with the fake motor backend for a bench test:
#   bash ~/Tri-State-Area/fleet_v4/scripts/run_collector.sh ferb motor_driver:=fake
set -euo pipefail

robot="${1:-}"
case "$robot" in
  phineas|ferb) ;;
  *)
    echo "Usage: $0 <phineas|ferb> [launch args]" >&2
    exit 1
    ;;
esac
shift

repo_root=$(cd "$(dirname "$0")/../.." && pwd)

# The bracket keeps pkill from matching its own command line.
pkill -f '[c]ollector_node' || true
sleep 1

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
set +u
source /opt/ros/lyrical/setup.bash
source "$repo_root/install/setup.bash"
set -u

current_ip=$(hostname -I | awk '{print $1}')
echo "fleet_v4 $robot on http://$(hostname).local:8081/ (DHCP address: ${current_ip:-unknown})"
exec ros2 launch fleet_v4_ros collector.launch.py robot:="$robot" "$@"
