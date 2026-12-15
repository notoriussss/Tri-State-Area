#!/usr/bin/env bash
# Sets up a collector Raspberry Pi 5 (Ubuntu 26.04, ROS 2 Lyrical) for fleet_v4 and builds
# interfaces + fleet_v4 into the repository workspace.
#
# The robots get their address by DHCP on whatever Wi-Fi is available (see add_wifi.sh), so
# nothing here pins an IP: the Pi is reached by mDNS as <hostname>.local through avahi.
#
# Run from anywhere on the Pi:
#   bash ~/Tri-State-Area/fleet_v4/scripts/setup_pi.sh <phineas|ferb>
# Then reboot so I2C and group permissions apply.
set -euo pipefail

robot="${1:-}"
case "$robot" in
  phineas|ferb) ;;
  *)
    echo "Usage: $0 <phineas|ferb>" >&2
    exit 1
    ;;
esac

repo_root=$(cd "$(dirname "$0")/../.." && pwd)
config_txt=/boot/firmware/config.txt

sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-gpiozero \
  python3-lgpio \
  python3-smbus2 \
  python3-yaml \
  i2c-tools \
  avahi-daemon \
  libnss-mdns \
  tmux

sudo systemctl enable --now avahi-daemon

if [ -f "$config_txt" ] && ! grep -qx "dtparam=i2c_arm=on" "$config_txt"; then
  echo "dtparam=i2c_arm=on" | sudo tee -a "$config_txt" >/dev/null
fi

for group in gpio i2c video dialout; do
  if getent group "$group" >/dev/null; then
    sudo usermod -aG "$group" "$USER"
  fi
done

cd "$repo_root"
set +u
source /opt/ros/lyrical/setup.bash
set -u

colcon build --symlink-install --base-paths interfaces fleet_v4

current_host=$(hostname)
if [ "$current_host" != "$robot" ]; then
  echo "WARNING: hostname is '$current_host', so the panel is http://$current_host.local:8081/."
  echo "         To reach it as $robot.local run: sudo hostnamectl set-hostname $robot"
fi

current_ip=$(hostname -I | awk '{print $1}')
echo "Done. Reboot (sudo reboot), then start with:"
echo "  bash $repo_root/fleet_v4/scripts/run_collector.sh $robot"
echo "Panel: http://$robot.local:8081/  (DHCP address right now: ${current_ip:-unknown})"
echo "If the campus Wi-Fi blocks multicast, give that address to the overhead PC"
echo "(overhead/wsl/robots.env ROS_STATIC_PEERS and overhead/overhead_ros/config/robots.yaml)."
