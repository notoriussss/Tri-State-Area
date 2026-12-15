#!/usr/bin/env bash
# Adds or updates a Wi-Fi network in Ubuntu netplan without removing existing ones.
#
# The robots move between networks (lab, campus, phone hotspot) and always use DHCP: add every
# network once and the Pi joins whichever is in range. Reach it afterwards as <hostname>.local.
#
# Usage:
#   bash fleet_v4/scripts/add_wifi.sh "SSID" "PASSWORD"
#   bash fleet_v4/scripts/add_wifi.sh "OpenSSID" ""
set -euo pipefail

if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
  echo "Usage: $0 <SSID> [PASSWORD]" >&2
  exit 1
fi

SSID="$1"
PASSWORD="${2:-}"
NETPLAN_FILE="/etc/netplan/60-fleet-wifi.yaml"

sudo python3 - "$NETPLAN_FILE" "$SSID" "$PASSWORD" <<'PY'
import os
import sys
import yaml

path, ssid, password = sys.argv[1], sys.argv[2], sys.argv[3]

if os.path.exists(path):
    with open(path, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
else:
    data = {}

net = data.setdefault("network", {})
net["version"] = 2
wifis = net.setdefault("wifis", {})
wlan0 = wifis.setdefault("wlan0", {})
wlan0["dhcp4"] = True
wlan0["optional"] = True
aps = wlan0.setdefault("access-points", {})

if password:
    aps[ssid] = {"password": password}
else:
    aps[ssid] = {}

with open(path, "w", encoding="utf-8") as fh:
    yaml.safe_dump(data, fh, sort_keys=True)

os.chmod(path, 0o600)
sys.stdout.write(f"Saved Wi-Fi {ssid!r} to {path}\n")
PY

sudo netplan apply
echo "Applied netplan. Current wlan0 status:"
ip -br addr show wlan0
