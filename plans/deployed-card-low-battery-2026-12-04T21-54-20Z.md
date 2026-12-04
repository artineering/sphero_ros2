# Deployed-robot card: low-battery flag

**Created:** 2026-12-04T21:54:20Z
**Status:** Approved (by user, via coordinator) -> Executed
**Complexity:** Low
**Technologies:** Flask (multirobot_webapp.py), vanilla JS (app.js), CSS

## Task Description
On the deployment page, a CONNECTED (status `running`) Sphero whose battery is
below 40% gets its whole unit card turned red. The battery % stays visible on
the card. No banner, no LED commands (BOLT firmware blinks red on its own).

Requirement change mid-task: originally red % + "LOW" badge; now the entire
card turns red (modifier class), % still shown.

## Data source
`/sphero/<ns>/status` heartbeat JSON `battery.percentage` -> FleetNode
`robots[name]['battery']` (set only by 'connected'/legacy heartbeats). The unit
cards poll `GET /api/spheros` (1 s), built by
`SpheroInstanceManager.get_all_instances()` + `_instance_detail()`.

"Not yet read": FleetNode defaulted `battery` to 0 before any heartbeat, which
would read as LOW. The device controller itself sends 100 before its first BLE
battery read (BatteryState default), so it never false-alarms.

## Changes
1. `multirobot_webapp.py`
   - FleetNode roster default `'battery': None` (was 0); `_publish_fleet_state`
     publishes `entry['battery'] or 0` so FleetRobot.battery_percentage is
     unchanged (still 0 before first heartbeat).
   - `_instance_detail()` adds `battery`: the FleetNode value only while status
     is `running`, else `None`.
2. `static/js/app.js` `unitTile()`: `[BAT]` row (`NN%` or `--`); card gets
   `unit--lowbat` when `battery != null && battery < BATTERY_AVAILABLE_PCT`.
   `renderFleet()` signature includes `battery` so the card re-renders on change.
3. `static/css/style.css`: `.unit--lowbat` red border + dark red tint
   background (also on hover); text tokens unchanged (single dark theme).
4. `test/test_instance_status.py`: detail expectations include `battery`;
   asserts None when not running / unread, value when running.

## Testing
- colcon build + colcon test multirobot_webserver; `node --check app.js`.
- Live (user): deploy a robot <40% -> card red with % shown; >=40% normal;
  card during connect shows `--` and is not red.
