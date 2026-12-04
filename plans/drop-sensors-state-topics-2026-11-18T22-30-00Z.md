# Drop /sphero/<ns>/sensors and /sphero/<ns>/state

**Created:** 2026-11-18T22:30:00Z
**Status:** Executed, awaiting live test (not committed)

## Task Description
Stop publishing `/sphero/<ns>/sensors` (SpheroSensor) and `/sphero/<ns>/state` (JSON)
from the device controller (10 Hz timer each robot, ~320 msg/s fleet-wide, stream fields
are 0 with SPHERO_SENSOR_STREAM=none) and make every consumer work without them.

## Analysis (consumers)
| Consumer | Reads | Real data? | Replacement |
|---|---|---|---|
| multirobot_webapp FleetNode._on_sensor | battery, last_seen | battery (5 s heartbeat cache) | battery from /status `battery.percentage` when not link-down; last_seen already from /status (15 s fresh, 5 s heartbeat) |
| statemachine controller sensor_callback | all fields as topic_value keys | x/y (external loc), battery | none in repo configs; drop sub. Configs can use dynamic topic_value on /localization/<n>/position or /battery |
| task controller state_callback | position, motion.heading | position = /localization pose (external_localization on by default); heading = commanded | subscribe /localization/<own>/position (PoseStamped) + /motion_cmd heading |
| websocket server (per-robot console) | /state -> state_update, /sensors -> sensor_update (JS logs only) | connection, battery, motion | build state_update from /status + /battery voltage + /motion_cmd |
| core Sphero.spin | does not emit motion_cmd | heading after spin came from 10 Hz refresh | emit motion after spin |
| kinect_field_tracking (deprecated) | /sensors telemetry fusion | stream fields only | list only |
| foxglove sphero_fleet_layout.json Plot panel | /sensors.* | stream fields (0) | list only |
| scripts/patrol_record.py | records sensors | - | list only (topic simply absent) |
| recorder node | regex /sphero/<ns>/.* | - | nothing to do |
| docs (README, ARCHITECTURE, doc/package.md, doc/development.md) | | | list only |

## Detailed Plan
1. Device controller: remove sensor_timer/publish_sensors, sensor_pub/state_pub, sensor_rate
   param + sensor_period, log lines, SpheroSensor import. update_sensors no longer called
   (its only effect was refreshing caches that commands already set).
2. Core sphero.py spin: `_emit_motion()` after the heading update.
3. Task controller: replace /state subscription with /localization/<own>/position
   (PoseStamped, best-effort QoS matching member subs) + /motion_cmd (heading).
   Drop current_state; "Starting task" log uses current_position.
4. Statemachine controller: drop /sensors subscription + callback + import.
5. Websocket server: drop /state & /sensors subs; subscribe /motion_cmd; synthesize
   latest_state from /status (+ /battery voltage) + motion_cmd and emit state_update.
6. Webserver: drop /sensors sub + _on_sensor; _on_status reads battery.percentage on
   'connected' / legacy heartbeats. Update docstrings.
7. Tests: update tests asserting publish_sensors / _on_sensor.
8. Build sphero_instance_controller, multirobot_webserver; run tests.

## Expected Outcomes
- No /sensors or /state topics; dashboard battery + running still update (5 s cadence).
- Task goto/proximity use overhead pose; reflect/spin use commanded heading.

## Potential Risks & Considerations
- Battery on the dashboard updates every 5 s instead of 10 Hz (value was 5 s anyway).
- Task controller now uses /localization pose even if a unit was spawned with
  external_localization=false (previously position stayed 0 with stream off).
- Per-robot console loses LED swatch, sensor fields (were 0) and position plot.
- reset_aim no longer subtracts device-location offset (was 0 with stream off).

## Testing Plan
- Unit tests (pytest --noconftest), colcon build.
- Live: dashboard battery/running, a goto + reflect task, per-robot console.

## Approval Status
- [x] Approved (user decision relayed)
- [x] Executed (build + unit tests green vs baseline; live test pending)
