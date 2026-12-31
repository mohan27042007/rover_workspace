#!/usr/bin/env bash
# Wait until the cable to the brain Pi is really up: the interface that holds
# IP (default 10.10.0.2) has the address AND a carrier (cable plugged in, brain
# port powered). Used by rover-camera.service before it starts the camera.
#
# Why: the launch pins Fast DDS to this one address. If the cable is down when
# a node starts, Fast DDS filters the interface out, finds nothing left and
# the node dies ("All whitelist interfaces were filtered out"), measured
# 2026-12-30. Waiting here lets the camera Pi boot in any order with the brain.
#
#   wait_for_link.sh [IP]
set -u
IP="${1:-10.10.0.2}"
said=0
while true; do
  IF=$(ip -4 -o addr show | awk -v ip="$IP" '{split($4,a,"/"); if (a[1]==ip) {print $2; exit}}')
  if [ -n "$IF" ] && [ "$(cat "/sys/class/net/$IF/carrier" 2>/dev/null)" = 1 ]; then
    [ "$said" = 1 ] && echo "cable up on $IF ($IP), starting"
    exit 0
  fi
  if [ "$said" = 0 ]; then
    echo "waiting for the cable to the brain Pi (${IF:-no interface} with $IP has no link yet)"
    said=1
  fi
  sleep 1
done
