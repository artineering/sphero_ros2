# Simplify Kinect Identity Registration to a Single Node + One Service

**Created:** 2026-06-21T00:00:00
**Status:** Pending Approval

## Task Description
Replace the over-engineered two-node, two-custom-service Kinect identity
registration workflow with ONE linear, blocking `~/register` (`std_srvs/Trigger`)
routine living entirely inside `kinect_tracker_node.py`. Registration is a
one-shot setup phase: depth tracking PAUSES while it runs, so depth and RGB are
never grabbed concurrently (the USB 2.0 dual-stream problem disappears without
any service handshaking).

## Analysis
Current design (to be torn down):
- `kinect_identity_registrar_node.py` (separate node) drives the probe sequence
  and calls the tracker over 4 services: `identify_probe`, `commit_identities`,
  `begin_registration`, `end_registration` (+ `reset_identities`).
- Two custom srvs: `IdentifyProbe.srv`, `CommitIdentities.srv`.
- The tracker exposes all those services + a registration-mode gate.

Everything needed for the simpler design already exists in `kinect_tracking.py`:
- `detect_blobs(depth, baseline, intr, cfg)` -> ground-plane `(X,Y)` measurements.
- `project(X, Y, z, intr)` -> back-project a ground point to a depth pixel `(u,v)`
  (the tracker already uses this in `_tick`).
- `sample_track_patches`, `probe_hue_response`, `detect_lit_blob` -> the pure
  RGB-probe helpers (KEEP + keep their tests).
- `FreenectSource.get_depth/get_video/stop/close` -> `stop()` calls
  `freenect.sync_stop()`, which is exactly the depth<->video switch we need.

Key point: `detect_blobs` returns only `(X,Y)` ground coords, not pixels. The new
routine projects each blob's `(X,Y)` back to a pixel via `project()` (same `z`
trick the tracker uses) so it can sample RGB patches there. No change to
`detect_blobs`.

## Detailed Plan

### Step 1: Delete the separate registrar node + its entry point
- Files: delete `aruco_slam/aruco_slam/kinect_identity_registrar_node.py`;
  remove its `console_scripts` line in `aruco_slam/setup.py`.
- Delete its test `test/test_led_payload.py` (it imports the deleted module).
  The all-off / led-payload coverage moves to a new small test (Step 8) against
  helpers that now live in the tracker node.

### Step 2: Delete the custom service interfaces
- Files: delete `multirobot_msgs/srv/IdentifyProbe.srv` and
  `multirobot_msgs/srv/CommitIdentities.srv`.
- Edit `multirobot_msgs/CMakeLists.txt`: remove the two `srv/...` lines from
  `rosidl_generate_interfaces` (keep the two msg lines + DEPENDENCIES).

### Step 3: Strip the tracker node of the old services + registration-mode plumbing
In `kinect_tracker_node.py`:
- Remove `from multirobot_msgs.srv import CommitIdentities, IdentifyProbe`.
- Remove the `begin_registration_state` / `end_registration_state` module helpers
  and their tests (`test/test_registration_mode.py`).
- Remove the services `~/identify_probe`, `~/commit_identities`,
  `~/reset_identities`, `~/begin_registration`, `~/end_registration` and their
  handler methods `_on_identify_probe`, `_on_commit_identities`,
  `_on_reset_identities`, `_on_begin_registration`, `_on_end_registration`.
- Remove `_grab_patches` (its job is inlined into the new routine) and the
  `_frozen_uv` / `_registration_active` snapshot machinery, replaced by a single
  `_paused` flag.
- Keep `_publish_identified`, `_publish_identity_status`, `_tick`'s tracking core,
  the mm->cm math, `_name_safe`, `MM_TO_CM`, and the source/baseline build.

### Step 4: Add the `_paused` gate to the timer
- In `_tick()`: early-return when `self._paused` is True (no depth grabbed during
  registration -> guarantees depth XOR video).
- Replace `_registration_active`/`_frozen_uv` init with `self._paused = False`.

### Step 5: Move the probe/roster params onto the tracker node
Declare on `KinectTrackerNode`:
- `probe_red` (0), `probe_green` (255), `probe_blue` (0),
- `matrix_settle_seconds` (1.0),
- `callsigns` (dynamic-typed list; default to the 10 real callsigns).
Keep the existing `rgb_patch`, `rgb_du`, `rgb_dv`, `probe_min_delta`,
`probe_ambiguous_ratio`. Cache `self._probe_rgb`, `self._matrix_settle`,
`self._param_callsigns`.
- Add a `/sphero_fleet/robots` `FleetState` subscription (only used as the
  fallback roster when `callsigns` is empty) -> `self._fleet_names`.

### Step 6: Add matrix/LED publish helpers + module payload helpers (reused from registrar)
Move these pure helpers into `kinect_tracker_node.py` (so the new test can import
them and the behavior matches the device controller contract):
- `_matrix_clear_payload()` -> `{'pattern': '', 'matrix': []}`
- `_led_payload(led_type, rgb)` -> `{'type', 'red', 'green', 'blue'}`
- `SOLID_FILL = [1]*64`
Add lazy publisher helpers on the node: `sphero/<name_safe>/matrix` and
`sphero/<name_safe>/led`, plus `_all_off(roster)` (matrix clear + front/back/main
off for every rostered Sphero) and `_light_green_one(name)` (solid green matrix to
one + its front/back off).

### Step 7: Add the single `~/register` service + the one linear routine
- Service: `self.create_service(Trigger, '~/register', self._on_register)`.
  Re-calling it re-registers (this IS the reset).
- `_on_register(request, response)` runs ONE blocking linear method:
  1. `self._paused = True` (timer early-returns; no depth during registration).
  2. `self._source.stop()` then grab a few depth frames; on the LAST frame run
     `detect_blobs(...)` with the node's tuned `cfg` -> list of `(X,Y)` ground
     centroids. Project each to a pixel `(u,v)` via `project()`. Label them
     `0..k-1`. Store `blobs = [{'idx', 'uv', 'xy_cm'}]`. (No Kalman/association:
     Spheros are stationary.)
  3. `self._source.stop()` (drops depth); subsequent `get_video()` starts RGB
     alone.
  4. Resolve the roster (`callsigns` param, else `self._fleet_names`). For each
     callsign:
     - `_all_off(roster)` (matrix + front/back/main off on every Sphero),
     - grab ONE "pre" RGB frame, sample patches at the blob `(u,v)` positions,
     - `_light_green_one(name)`; `sleep(matrix_settle_seconds)`,
     - grab ONE "post" RGB frame, sample patches at the same `(u,v)`,
     - `detect_lit_blob(pre, post, probe_rgb, min_delta, ambiguous_ratio)` ->
       greenest blob index; if matched, bind `callsign -> blob idx`,
     - `_light_green_one`'s Sphero off (via `_all_off` at next iteration / a
       single blank at end). Log per-Sphero progress.
  5. `self._source.stop()` (video down); `self._paused = False` so depth resumes.
     Build the registered `(name -> blob xy_cm)` map. Because tracks restart from
     id 0 after the pause, we DON'T trust the old track ids: instead, after depth
     resumes, `_publish_identified` matches each live confirmed track to the
     nearest registered blob `(x,y)` by nearest-neighbor and publishes under that
     name. Implement a pure `assign_names_by_position(registered_xy, track_xy)`
     helper (greedy nearest-neighbor) for `_publish_identified` to call each tick.
     (Spheros are stationary right after registration, so nearest-neighbor is
     unambiguous; once moving, the existing per-track Kalman id is stable, but we
     keep re-assigning by nearest registered anchor — simplest correct behavior
     for the stationary setup. NOTE: see Risk re moving robots.)
  6. Fill the `Trigger` response: `success=True`, `message` summarizing e.g.
     `"registered 9/10: SB-3AAC->blob2, ...; unmatched: SB-418F"`. Also publish
     the existing latched identity String for the dashboard.

### Step 8: Tests (hardware-free)
- Delete `test/test_led_payload.py` and `test/test_registration_mode.py`
  (they import removed symbols).
- Keep `test/test_identity_probe.py` (helpers unchanged) and
  `test/test_kinect_units.py` (`MM_TO_CM`).
- Add `test/test_register_assign.py`:
  - `assign_names_by_position`: registered anchors at known `(x,y)` + a permuted
    set of track positions -> correct name per nearest track; and an extra
    unmatched track stays unnamed.
  - the all-off payload set (`_matrix_clear_payload` + `_led_payload` front/back/
    main off) — porting the deleted led-payload assertions to the new module.

### Step 9: Config + launch
- Rewrite `config/kinect_identity.yaml` to the single `kinect_tracker_node`
  section: `source: kinect`, `baseline_path`, tuned detector params
  (`include_holes: false`, `height_min: 50.0`, `min_area: 120`, plus the rest),
  `callsigns: [10 real]`, `probe_red/green/blue` (green), `matrix_settle_seconds`,
  and the rgb patch/offset + probe params. Drop the registrar section.
- Rewrite `launch/kinect_identity.launch.py` to launch ONLY the tracker node.

### Step 10: Build + validate (NO hardware)
- `colcon build --packages-select multirobot_msgs` (must succeed after srv removal).
- `source install/setup.bash`; `colcon build --packages-select aruco_slam`.
- `colcon test --packages-select aruco_slam --pytest-args -k "identity_probe or kinect_units or register_assign"`
  OR run the pure tests directly with pytest; all green.
- Do NOT launch any node that opens the camera or commands Spheros.

## Expected Outcomes
- One node (`kinect_tracker_node`), one new service `~/register`
  (`std_srvs/Trigger`), one linear routine. No custom srvs. ~200+ lines removed.
- `colcon build` succeeds for both packages.
- Helper unit tests stay green; a new small pure test covers nearest-neighbor name
  assignment + the all-off payload set.

## Potential Risks & Considerations
- **Moving robots after registration**: nearest-neighbor name re-assignment is
  correct only while robots are at/near their registered anchors. If they roam and
  cross, names can swap. This matches the approved "one-shot, stationary setup"
  scope; the Kalman track id is the stable handle once moving, but mapping track-id
  ->name across the pause is impossible (ids reset). Flagging explicitly: if you
  want identity to survive motion, registration should bind to the FIRST post-pause
  confirmed track id nearest each anchor and then stick to that id. I can do that
  variant instead — say the word. Default plan: re-assign by nearest anchor each
  tick (simplest, correct for stationary).
- `colcon build` of `multirobot_msgs` regenerates interfaces; any other package
  importing `IdentifyProbe`/`CommitIdentities` would break. Only the registrar
  imported them (being deleted), so this is safe — will grep to confirm.
- `freenect.sync_stop()` is invoked via `self._source.stop()`; on the `sim`
  source `stop()` is a no-op and `get_video` returns `{}` patches, so a sim
  `~/register` cleanly reports 0 matches (no crash).
- Blocking the executor during `~/register`: the routine runs inside the service
  callback and blocks ~`len(roster) * matrix_settle` seconds. Tracking is paused
  anyway, so a single-threaded executor is fine; will keep MultiThreaded to be safe.

## Testing Plan
- `colcon build` both packages — success.
- Pure pytest (`test_identity_probe`, `test_kinect_units`, `test_register_assign`)
  — all pass, no hardware.
- User live-tests on the Kinect + fleet: relaunch + trigger commands provided in
  the final report.

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
