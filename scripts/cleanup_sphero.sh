#!/usr/bin/env bash
# Tear down all Sphero ROS2 processes (webserver, per-instance websocket servers,
# device/task/state-machine controllers, kinect tracker) and clear the ROS graph
# daemon. Use before restarting the stack to avoid orphaned grandchildren from a
# Ctrl+C'd webserver holding BLE links / ports.
set -u

PATTERN="multirobot_webapp|sphero_instance_websocket_server|device_controller_node|task_controller_node|state_machine_controller|field_tracker_node"

echo "== Sphero stack cleanup =="

echo "-- processes before --"
pgrep -af "$PATTERN" | grep -v "cleanup_sphero" || echo "  (none running)"

echo "-- killing (SIGTERM, then SIGKILL) --"
# exclude this script's own pid from the match
pkill -TERM -f "$PATTERN"
sleep 2
pkill -KILL -f "$PATTERN" 2>/dev/null

echo "-- processes after --"
if pgrep -af "$PATTERN" | grep -v "cleanup_sphero" >/dev/null; then
    echo "  WARNING: survivors:"
    pgrep -af "$PATTERN" | grep -v "cleanup_sphero"
else
    echo "  clean (nothing left)"
fi

echo "-- restarting ROS2 daemon --"
ros2 daemon stop  >/dev/null 2>&1
ros2 daemon start >/dev/null 2>&1
echo "  daemon restarted"

echo "== done =="
