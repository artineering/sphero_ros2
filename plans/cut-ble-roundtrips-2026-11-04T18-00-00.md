# Cut per-robot BLE round trips (battery + liveness)

**Created:** 2026-11-04T18:00:00
**Status:** Approved (relayed by coordinator; user approved the change)

## Task Description
Idle robot makes ~21 blocking BLE round trips/s (20 battery reads from the 10 Hz
sensor tick + 1 liveness probe). Cut that to ~0 while keeping /status, /battery
and drop detection working.

## Analysis
- `SpheroState.update_from_device()` (10 Hz) reads Power voltage + percentage.
  Battery is only published every 5 s by `publish_heartbeat()`.
- `_ble_liveness_probe()` (1 Hz) calls `check_link()` = 1 voltage read.
- spherov2 0.13.0 (identical md5 on Pi5 and workers .11-.14) streams sensor
  packets every 250 ms; `Toy.add_sensor_streaming_data_notify_listener` is the
  same hook SensorControl and the EduAPI use; dispatch runs on the toy's
  listener pool and iterates over a copy, so adding a listener is safe.

## Detailed Plan
1. state.py: move the battery block verbatim into `update_battery_from_device()`.
2. sphero.py: add `Sphero.update_battery()` wrapper (mirrors `update_sensors`).
3. node: call `update_battery()` at the top of `publish_heartbeat()`, and once
   before the initial/rebind 'connected' /status so it carries a real value.
4. node: register a sensor-stream listener that stamps `time.monotonic()`;
   probe skips the round trip if the stamp is younger than
   `BLE_STREAM_FRESH_SEC` (env `SPHERO_BLE_STREAM_FRESH_SEC`, 1.5 s).
   Otherwise existing check_link path, unchanged. Re-attach on rebind.
5. Tests: new counting tests in test_ble_liveness.py; fixture sets the new attr.
6. Run tests before/after; `colcon build --packages-select sphero_instance_controller`.

## Expected Outcomes
Idle robot: 21 -> 0.4 round trips/s (2 reads per 5 s heartbeat) while the stream runs.

## Potential Risks & Considerations
- Stream not running on some robot -> probe falls back to today's behaviour.
- Robot idle-sleep previously masked by constant traffic; spherov2 EduAPI pings
  on will_sleep_notify (BOLT registers it). If streaming stops on sleep the probe
  fallback resumes round trips.
- /sensors battery_percentage now refreshes every 5 s instead of 10 Hz.
- Silent-drop detection gets up to +1.5 s later; disconnect-listener path unchanged.

## Testing Plan
pytest before/after; new unit tests; live test 4 robots/1 Pi then 16.

## Approval Status
- [x] Approved
- [x] Executed (2026-11-04; built, not committed, pending live test)
