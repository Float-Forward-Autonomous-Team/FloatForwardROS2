#!/usr/bin/env bash
# Record the public page's topics until the race is over. Runs inside the container, see `make record`.
#   record_public.sh <max seconds> <topic>...
# Stops a few seconds after race_day publishes the day's result, after <max seconds>, or on Ctrl+C.
set -uo pipefail
max_s=$1
shift
bag=/ws/src/boat/recordings/usv01_$(date +%Y%m%d_%H%M%S)
mkdir -p "$(dirname "$bag")"

# timeout runs the recorder in the background, so it must not read the keyboard for its pause key
timeout -s INT "$max_s" ros2 bag record -s mcap -o "$bag" --topics "$@" </dev/null &
recorder=$!
# the result is latched: a race that finished before the recording started would stop it at once
(
  ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
    /race/result std_msgs/msg/String >/dev/null 2>&1 &&
    sleep 10 && echo "race over, stopping the recording" && kill -TERM "$recorder"
) &
watcher=$!
trap 'kill -TERM "$recorder" 2>/dev/null' INT TERM # timeout passes it on to the recorder

# a trapped signal interrupts wait, and the recorder still has to close its file
while kill -0 "$recorder" 2>/dev/null; do wait "$recorder"; done
pkill -P "$watcher" 2>/dev/null
kill "$watcher" 2>/dev/null
ros2 bag info "$bag"
