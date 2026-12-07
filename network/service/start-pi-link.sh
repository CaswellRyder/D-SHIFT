#!/bin/sh
# Install alongside pi-link and ground.key in the private service directory.
set -eu
umask 077
cd /home/pacman/dtr-ground-station
# The user service can start before NetworkManager assigns the hotspot address.
ap_ip=192.168.50.1
command -v ip >/dev/null
remaining=360
until ip -4 -o address show dev wlan0 to "$ap_ip/32" | grep -q ' inet '; do
  if [ "$remaining" -eq 0 ]; then
    echo "Timed out waiting for $ap_ip on wlan0" >&2
    exit 1
  fi
  sleep 0.25
  remaining=$((remaining - 1))
done
mkdir -p journals
# Keep the newest 30 session journal directories so microSD ENOSPC cannot abort flight.
ls -1dt journals/session-* 2>/dev/null | tail -n +31 | while IFS= read -r old_dir; do
  [ -n "$old_dir" ] && rm -rf -- "$old_dir"
done || true
session_dir=$(mktemp -d journals/session-XXXXXXXX)
set --
if [ -r /dev/i2c-1 ] && [ -w /dev/i2c-1 ]; then
  set -- --motor-i2c-bus 1
fi
exec ./pi-link --bind "$ap_ip" --port 47110 \
  --key-file /home/pacman/dtr-ground-station/ground.key \
  --journal "$session_dir/pi.jsonl" --seconds 0 --start-paused=true \
  --portal-listen "$ap_ip:8782" \
  --source-url http://127.0.0.1:8771/api/telemetry "$@"
