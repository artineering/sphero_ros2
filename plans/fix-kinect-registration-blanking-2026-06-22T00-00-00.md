# Fix Kinect Identity-Registration Probe Blanking

**Created:** 2026-06-22T00:00:00
**Status:** Pending Approval

## Task Description
During Kinect identity registration, multiple Sphero matrices stay green at once
because the reset/blank between probes does not take effect. Required invariant:
at any instant exactly ONE matrix is lit in the arena. Fix the reset so it
definitively blanks a solid fill, broadcast the reset to the whole deployed
fleet, eliminate the DDS first-message drop, and serialize so only one is lit.

File: `src/aruco_slam/aruco_slam/kinect_tracker_node.py`
Package: `aruco_slam` (ament_python, ROS2 Rolling)

## Analysis (root causes confirmed in code)

1. **`clear_matrix()` does NOT reliably blank a solid pixel fill.**
   - `set_matrix()` (`core/sphero/sphero.py:387-414`) lights the matrix by calling
     `self.api.set_matrix_pixel(row, col, Color(...))` for every non-zero cell — it
     writes the BOLT LED-matrix pixel buffer.
   - `clear_matrix()` (`core/sphero/sphero.py:438-453`) calls
     `self.api.clear_matrix()`, a different spherov2 frame-clear path.
   - In spherov2/BOLT these two paths are not guaranteed to correspond, so a
     pixel-buffer solid fill is not reliably wiped by `clear_matrix()`. This is the
     primary live bug: greens render but never blank, so they accumulate.
   - `device_controller.matrix_callback` (lines 497-534) routes `{'pattern':'',
     'matrix':[]}` -> `clear_matrix()`. The aruco node's `_matrix_clear_payload()`
     emits exactly that, so the node's reset currently rides the unreliable path.
   - **Fix:** reset the matrix with an explicit BLACK solid fill — a custom matrix
     `[1]*64` at RGB (0,0,0). That drives the SAME `set_matrix_pixel` path that lit
     the matrix, overwriting every pixel to black. `set_matrix` no-ops only on
     empty input; a 64-element custom_matrix is honored, and brightness>0 lights
     each pixel to Color(0,0,0) = off. This definitively blanks a solid fill.

2. **Broadcast scope is roster-only.** `_all_off(roster)` blanks only the probe
   roster. The node already subscribes to `/sphero_fleet/robots` for `_fleet_names`.
   The step-1 broadcast reset must cover the whole DEPLOYED fleet (union of
   `_fleet_names` and the roster), while the per-callsign probe loop still iterates
   the roster only.

3. **Lazy publishers + immediate publish drop the first resets (DDS discovery
   race).** `_matrix_pub`/`_led_pub` create the publisher on first use and publish
   immediately; the device-controller subscription may not be matched yet, so the
   first resets are silently dropped. Fix: pre-create matrix+led publishers for the
   full deployed reset set up front and let discovery settle briefly before the
   first publish.

4. **Serialization timing.** After a callsign's reset there is no settle before the
   next callsign is lit. Add an explicit reset settle so the loop never has two lit.

Out of scope / keep intact: depth blob detection, the
`z = floor_mm - sphere_height` projection, the bind-once name->track-id on resume,
`assign_names_by_position`, `detect_lit_blob`.

## Detailed Plan

### Step 1: Add a definitive BLACK-fill matrix reset payload
- File: `kinect_tracker_node.py`
- Add module helper `_matrix_black_payload()` returning a solid-fill BLACK command:
  `{'matrix': SOLID_FILL, 'red': 0, 'green': 0, 'blue': 0}` (mirrors
  `_light_green_one`'s shape so it hits `set_matrix_pixel`, not `clear_matrix`).
- Keep `_matrix_clear_payload()` (still used/tested elsewhere) but stop using it as
  the registration reset.
- Expected outcome: a reset payload that overwrites every matrix pixel to off.

### Step 2: Compute the deployed reset set; add a reset-settle param
- Add `_reset_settle_seconds` param (default 0.5) for the post-reset settle.
- Add `_deployed_reset_names()` -> sorted union of `self._fleet_names` and the
  roster, so step-1 broadcast covers every deployed Sphero, not just the roster.

### Step 3: Pre-create publishers + let discovery settle
- Add `_discovery_settle_seconds` param (default 1.0).
- New `_prime_publishers(names)`: create matrix + led publishers for every name in
  the deployed reset set up front, then `time.sleep(_discovery_settle_seconds)`
  once so the device-controller subscriptions match before the first publish.
- Call it at the very start of `_run_registration` (before the first reset).

### Step 4: Rewrite `_all_off` to use the BLACK fill over the given set
- `_all_off(names)`: for each name publish the BLACK-fill matrix reset
  (`_matrix_black_payload`) + front/back/main LEDs off. Operates on whatever name
  set it is given (deployed set for the broadcast, single name for per-callsign).
- Add `_reset_one(name)`: BLACK-fill matrix + front/back/main off for ONE callsign,
  used in step 2e of the loop.

### Step 5: Wire the desired workflow into `_run_registration`
- Compute `deployed = self._deployed_reset_names()` and `roster`.
- `_prime_publishers(deployed)` (discovery settle).
- Step 1 broadcast: `_all_off(deployed)` then settle `_reset_settle_seconds`.
- Per-callsign loop (serialized): `pre = _grab_patches`; `_light_green_one(name)`;
  `sleep(_matrix_settle)`; `post = _grab_patches`; `detect_lit_blob`; record;
  `_reset_one(name)`; `sleep(_reset_settle_seconds)` BEFORE the next callsign.
- On exit: `_all_off(deployed)` once more.
- Keep the depth-detect, projection, anchor map, pending-assign, summary logic.

### Step 6: Tests (hardware-free)
- File: `src/aruco_slam/test/test_register_assign.py` (extend) — add:
  - `test_matrix_black_payload_is_solid_off`: asserts `_matrix_black_payload()` is a
    64-cell solid fill at RGB 0,0,0 (the definitive-blank helper).
- File: `src/aruco_slam/test/test_identity_probe.py` or a small new pure test for
  the deployed-reset-set union (`_deployed_reset_names` logic) IF it can be made
  pure without spinning a node; otherwise factor the union into a module-level pure
  function `deployed_reset_set(fleet_names, roster)` and unit-test that.

### Step 7: Build + validate
- `colcon build --packages-select aruco_slam`
- `colcon test --packages-select aruco_slam --pytest-args -k "register_assign or identity_probe or kinect_units"`
  (hardware-free unit tests only; no node spin, no freenect, no camera).

## Expected Outcomes
- Matrix reset definitively blanks a solid fill (BLACK pixel overwrite).
- Step-1 broadcast resets every deployed Sphero (matrix + all LEDs).
- First resets are not dropped (publishers primed + discovery settle).
- Exactly one matrix lit at any instant during the probe loop.

## Potential Risks & Considerations
- `_prime_publishers` + settle adds a one-time delay at registration start
  (~1 s). Acceptable; registration is a blocking setup phase.
- Union reset set assumes `/sphero_fleet/robots` has been received; if the fleet
  topic is silent the set falls back to the roster (still correct, just narrower).
- BLACK solid fill assumes BOLT; non-BOLT devices `set_matrix` returns False
  harmlessly (same as today).
- No git commit. User live-tests on the real Kinect + BLE fleet.

## Testing Plan (hardware-free here; user live-tests on hardware)
- Build succeeds.
- Extended unit tests pass (`_matrix_black_payload`, deployed-reset-set).
- Existing tests stay green.

## Relaunch + trigger (for the user, on hardware)
- Rebuild + source:
  `cd ~/sphero_ros2 && colcon build --packages-select aruco_slam && source install/setup.bash`
- Relaunch the tracker (real camera):
  `ros2 run aruco_slam kinect_tracker_node --ros-args -p source:=kinect -p baseline_path:=<baseline.npy>`
  (or `ros2 launch aruco_slam kinect_tracker.launch.py` with kinect overrides)
- Trigger registration:
  `ros2 service call /kinect_tracker_node/register std_srvs/srv/Trigger {}`

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
