#!/usr/bin/env bash
# Run ON THE MAC: start the wheel test page on the Pi and open it here.
#
#   robot/scripts/wheels.sh              real wheels - raised off the ground only
#   robot/scripts/wheels.sh --practice   nothing moves
#
# The page stays on the Pi's own 127.0.0.1; ssh carries it here. Works over the
# Pi's own Wi-Fi (10.42.0.1) or any network both are on. Ctrl-C stops it.
set -euo pipefail

KEY=$HOME/.ssh/robotpi
PORT=8090

pi=
for host in 10.42.0.1 robotpi.local; do
  if nc -z -G 3 "$host" 22 >/dev/null 2>&1; then pi=$host; break; fi
done
if [[ -z $pi ]]; then
  echo "Can't find the Pi. Is it on, and is this Mac on its Wi-Fi?" >&2
  exit 1
fi
if curl -s -o /dev/null -m 2 "http://localhost:$PORT/"; then
  echo "Something on this Mac is already using port $PORT. Is the page open in another Terminal? Press Control-C there first." >&2
  exit 1
fi
echo "Found the Pi at $pi. Starting..."

# HostKeyAlias: the same Pi answers at both addresses, so hold both to one key.
# ServerAlive: notice a dead connection in about 6 seconds.
SSH=(ssh -i "$KEY" -o HostKeyAlias=robotpi.local -o ConnectTimeout=8
  -o ServerAliveInterval=2 -o ServerAliveCountMax=3)

# A page left behind by a dropped connection would still hold the port.
"${SSH[@]}" "robot@$pi" "fuser -s -k -TERM $PORT/tcp; sleep 1; true"

# Open the browser once the page answers, unless this script ends first.
(for _ in $(seq 20); do
  sleep 1
  if curl -s -o /dev/null -m 2 "http://localhost:$PORT/state"; then
    open "http://localhost:$PORT"
    exit
  fi
done) &
opener=$!
trap 'kill $opener 2>/dev/null || true' EXIT

option=
if [[ ${1:-} == --practice ]]; then option=--practice
elif [[ $# -gt 0 ]]; then echo "The only option is --practice." >&2; exit 1; fi
"${SSH[@]}" -t -o ExitOnForwardFailure=yes -L "127.0.0.1:$PORT:127.0.0.1:$PORT" "robot@$pi" \
  "cd ~/e && PYTHONPATH=robot/ros2_ws/src/robot_base exec python3 -u -m robot_base.wheel_test_site $option"
