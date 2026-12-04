# Restore initial LEDs and matrix arrow after BLE rebind

**Created:** 2026-11-16T00:00:00Z
**Status:** Pending Approval

## Task Description
After a BLE drop and successful `_reconnect()`, the robot (seen on SB-3660) comes back dark:
`rebind_connection()` re-applies the sensor stream and battery but not the initial LEDs/matrix,
and a freshly connected Sphero starts dark.

## Analysis
- `SpheroInstanceDeviceController.__init__` (sphero_instance_device_controller_node.py ~L275-284)
  calls `set_led` front green / back red / main off, then `set_matrix('arrow_right', None, r, g, b)`
  with r/g/b each `128 * random.randint(0,2)`.
- `rebind_connection()` (~L1020) never repeats this.
- test/test_ble_liveness.py builds the node with `object.__new__` and a real `Sphero` over a
  MagicMock api, so any attribute the new method reads must be added to the `node` fixture.
- The file already carries uncommitted BLE round-trip-cut changes (+115/-2); edits stay surgical.

## Detailed Plan

### Step 1: Extract helper + store colour
- File: src/sphero_instance_controller/sphero_instance_controller/sphero_instance_device_controller_node.py
- In `__init__`: compute the random arrow colour once into `self._arrow_rgb = (red, green, blue)`,
  then call `self._apply_initial_leds()` in place of the inline block (same position, same order).
- New method `_apply_initial_leds(self)`: the three `set_led` calls + `set_matrix('arrow_right', None, *self._arrow_rgb)`.
- In `rebind_connection()`: call `self._apply_initial_leds()` after `_apply_sensor_stream()`,
  before `update_battery()` / `publish_connection_state('connected')`.

### Step 2: Test
- File: src/sphero_instance_controller/test/test_ble_liveness.py
- Fixture: add `n._arrow_rgb = (128, 0, 256)` (one line) so existing rebind tests keep working.
- New test `test_rebind_restores_initial_leds_and_arrow_colour`: wrap `node.sphero.set_led` /
  `set_matrix` in MagicMocks, rebind twice, assert front/back/main set_led calls and
  `set_matrix('arrow_right', None, *node._arrow_rgb)` each time (same colour across rebinds).

### Step 3: Verify
- `cd /home/svaghela/sphero_ros2/src/sphero_instance_controller && python3 -m pytest test/ -q`
- `cd /home/svaghela/sphero_ros2 && source /opt/ros/rolling/setup.bash && colcon build --packages-select sphero_instance_controller`

## Expected Outcomes
- Reconnected robots come back with front green, back red, main off and the same arrow colour as at startup.
- All package tests pass; build succeeds; new controllers spawned on worker Pis (NFS install/) get the fix.

## Potential Risks & Considerations
- Known limitation (by design): LEDs set later by other commands (e.g. overhead tracker post-link LEDs)
  are NOT restored; the robot reverts to the startup scheme until those are re-sent.
- `set_matrix` on rebind blocks the (single-threaded) controller for the duration of the matrix write,
  as it already does at startup; it runs on the reconnect path, which is already blocking.
- No commit; running controllers are not restarted (they keep old code until respawned).
- Other uncommitted changes in the package are left untouched.

## Testing Plan
- Unit tests above. Live: drop a robot's BLE link (e.g. power-cycle), confirm LEDs/arrow reappear after reconnect,
  on a newly spawned controller.

## Approval Status
- [x] Waiting for user approval
- [ ] Approved
- [ ] Executed
