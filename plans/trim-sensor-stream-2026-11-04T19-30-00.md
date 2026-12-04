# Trim the Sphero sensor stream to what's used (configurable)

**Created:** 2026-11-04T19:30:00
**Status:** Approved (relayed by coordinator; user approved the change)

## Task Description
After connect the SpheroEduAPI streams every sensor of the model (BOLT 9, Mini 5)
at 150 ms (`ToyUtil.set_robot_state_on_start` sets 150; v2.py's 250 is overridden).
Only attitude (yaw) is consumed. Keep the stream (it feeds the liveness probe)
but trim it to `sensor_stream` at `sensor_stream_interval_ms`.

## Analysis
- `SensorControl` (controls/v2.py) has no "replace"; every enable/disable/
  set_interval runs `__update` = stop mask(0) + extended mask + start mask.
  Its `__enabled`/`__enabled_extended` dicts are also the stream decode table,
  so masks must go through it, not straight to the toy.
- ROS2 rejects `-p sensor_stream:=[]` (ParameterUninitializedException), so an
  empty-list sentinel can't be set from the CLI: use `['default']` instead.
- Spawn chain: worker agent / webserver -> websocket server (argv) -> device
  controller (`-p`). All Popen calls inherit env, matching the existing
  `SPHERO_BLE_*` env tunables, so env-backed param defaults need no plumbing code.
- Dropped-sensor consumers: `Sphero.reset_aim()` does `get_location().get(...)`
  and would raise -> never resets aim (fix with `or {}`); kinect_field_tracking
  fuses velocity/accel/gyro from /sensors (report, not changed);
  internal localization (external_localization=false) needs locator (warn).

## Detailed Plan
1. node: params `sensor_stream` (default env SPHERO_SENSOR_STREAM or ['attitude']),
   `sensor_stream_interval_ms` (env SPHERO_SENSOR_STREAM_INTERVAL_MS or 500).
2. node: `_apply_sensor_stream()`: validate names against robot.sensors +
   extended_sensors (warn/skip unknown), set interval + clear enabled sets on
   SensorControl, one `enable(*known)` = one mask update. Called at init and in
   `rebind_connection()`.
3. node: startup warning if interval > half of BLE_STREAM_FRESH_SEC.
4. sphero.py: `reset_aim` tolerates a missing locator reading.
5. Tests: new tests in test_ble_liveness.py using the real spherov2 SensorControl
   over a mock toy; fixture sets the new attrs.
6. pytest before/after; colcon build sphero_instance_controller.

## Expected Outcomes
Per robot: BOLT ~590 -> ~42 B/s stream payload; Mini ~390 -> ~38 B/s (estimates).

## Potential Risks & Considerations
- Touches spherov2 0.13.0 private SensorControl state (name-mangled); guarded,
  falls back to leaving the stream untouched with a warning.
- One packet in flight with the old layout may decode as garbage attitude once.
- Anything reading accel/gyro/velocity/locator from /sensors now sees 0 / last value.

## Testing Plan
pytest; live test: `ros2 topic hz /sphero/<n>/sensors` yaw updates, liveness
probe stays quiet, reset_aim works, `sensor_stream:=['default']` restores full set.

## Approval Status
- [x] Approved
- [x] Executed (2026-11-04; built, not committed, pending live test)
