# Fix Kinect Identity-Registration Bugs (concurrent stream corruption + multi-green)

**Created:** 2026-06-21T23-22-53Z
**Status:** Pending Approval

## Task Description
Fix two live-testing bugs in the `aruco_slam` Kinect identity-registration workflow:
1. (CRITICAL) Depth + RGB streamed concurrently on the Kinect v1 / USB 2.0 bus
   corrupts the depth stream (`Invalid magic`, `Lost too many packets`), making
   every `identify_probe` return `no_tracks`.
2. Multiple Spheros lit green at once during registration (must be strictly
   one-at-a-time; all others fully dark including the LED matrix).

CONSTRAINT: No hardware runs. Only edit files, `colcon build`, and run
hardware-free unit tests. User live-tests.

## Analysis

### Bug 1 root cause (confirmed in code)
- `kinect_tracker_node._tick()` runs at 30 Hz and calls
  `self._source.get_depth()` every frame -> depth isochronous stream is ALWAYS
  live.
- `_on_identify_probe()` -> `_grab_patches()` -> `self._source.get_video()` ->
  the RGB isochronous stream starts WHILE depth is still streaming.
- libfreenect's sync API keeps both streams alive once each has been requested.
  On the Pi's USB 2.0 bus both isochronous streams cannot be sustained
  concurrently -> packet corruption -> depth dies -> 0 tracks -> `no_tracks`.
- The `MultiThreadedExecutor` is explicitly designed to interleave the timer and
  the probe service, which guarantees the concurrent-stream condition.

### Bug 1 fix approach (registration mode, depth XOR video)
Spheros are STATIONARY during registration, so freeze positions and go
video-only for the pass:
- Add a `_registration_active` flag + a snapshot dict `_frozen_uv`.
- New service `~/begin_registration` (std_srvs/Trigger):
  snapshot the current confirmed tracks' `(u,v)` and `xy_cm` into
  `_frozen_*`, set `_registration_active=True`, and call
  `freenect.sync_stop()` so the depth stream is torn down. After this the
  30 Hz timer must NOT call `get_depth()`.
- `_tick()`: when `_registration_active` is True, return immediately (do not
  touch depth). This guarantees only video is requested during the pass.
- `_grab_patches()` during registration samples RGB at the FROZEN `(u,v)`
  (not the live `_track_uv`, which is no longer being updated).
- New service `~/end_registration` (std_srvs/Trigger):
  call `freenect.sync_stop()` (tear down video), clear `_registration_active`,
  drop the frozen snapshot. The timer resumes calling `get_depth()`; the first
  depth grab restarts the depth stream cleanly (depth-only again).
- `commit_identities` keeps using the frozen `xy_cm`->no, commit just binds
  track_id->name; after `end_registration` the live timer repopulates
  `_track_xy_cm` so `_publish_identified()` works unchanged.

Add a `stop()` helper to `FreenectSource` that calls `self._fn.sync_stop()`
(distinct from `close()` so we can stop-without-destroy between modes). Use it
in begin/end. Guard so only one of depth/video is ever active.

Registrar side: call `begin_registration` once before the probe loop and
`end_registration` in a `finally` (so depth always resumes even on error/timeout).

### Bug 2 root cause (confirmed in code)
- `_blank_all_front_back()` blanks only front/back LEDs for the roster, never
  the matrices.
- `_revert(name)` clears only the just-probed Sphero. Dropped BLE matrix-clears
  on earlier Spheros accumulate -> several greens visible at once.

### Bug 2 fix approach
- New `_blank_matrix(name)` publishing the device controller's definitive clear
  payload `{'pattern': '', 'matrix': []}` (verified: this routes to
  `clear_matrix()` in `sphero_instance_device_controller_node.matrix_callback`,
  lines 511-512 -- the payload is correct; the live problem is BLE drops, not a
  wrong payload).
- New `_all_off(roster)`: for every Sphero, blank matrix + front/back + main LED.
  Called once at pass start (full fleet dark) AND re-asserted for all OTHER
  Spheros immediately before lighting Sphero[i] (belt-and-suspenders against
  dropped clears so greens cannot accumulate).
- Keep `_light(name)` lighting only Sphero[i]; keep `_revert(name)` after the
  probe.

### Matrix-clear payload verification
`{'pattern': '', 'matrix': []}` is already correct -- `matrix_callback` routes an
empty pattern + empty matrix to `self.sphero.clear_matrix()` (definitive off).
No payload change needed; reliability is handled by re-asserting off on all
other Spheros each iteration.

### Minor (placeholder callsigns)
Pinning the registrar's `callsigns` ROS param to the 10 real callsigns IS the
correct way to exclude SB-AAAA/SB-BBBB: `_roster()` returns the explicit
`callsigns` param when set, otherwise the live `/sphero_fleet/robots` names. The
placeholders only appear because the live fleet roster contained them. No code
change; set the param at launch/trigger. Will note in report.

## Detailed Plan

### Step 1: FreenectSource.stop() (kinect_tracking.py)
- Action: add `stop()` calling `self._fn.sync_stop()` (mode switch without
  destroying the wrapper); keep `close()` as-is.
- Files: `src/aruco_slam/aruco_slam/kinect_tracking.py`
- Verify: import + method exists; SimSource gets a no-op `stop()` too so the
  node can call it uniformly.

### Step 2: Registration mode in the tracker node
- Action:
  - Add `self._registration_active=False`, `self._frozen_uv={}`,
    `self._frozen_xy_cm={}`.
  - `_tick()`: early-return when `_registration_active` (no depth grab).
  - `_grab_patches()`: sample at `_frozen_uv` when registration active, else
    live `_track_uv`.
  - Add `~/begin_registration` + `~/end_registration` services
    (std_srvs/Trigger) in `_service_group`:
    - begin: snapshot `_track_uv`/`_track_xy_cm`, set flag, `source.stop()`.
    - end: clear flag, `source.stop()`, drop frozen snapshot.
- Files: `src/aruco_slam/aruco_slam/kinect_tracker_node.py`
- Verify: builds; pure begin/end state transition unit-tested via a thin
  testable helper (see Step 4).

### Step 3: Registrar fleet-blanking + one-at-a-time + begin/end calls
- Action:
  - Add `_blank_matrix(name)`, `_all_off(roster)`.
  - In `_run_pass`: call `begin_registration` (new client) before the loop;
    `_all_off(roster)` at start; before each `_light(name)` re-assert off on all
    OTHER roster Spheros; `end_registration` in `finally`.
  - Add Trigger clients `/kinect_tracker_node/begin_registration` and
    `/end_registration`.
- Files: `src/aruco_slam/aruco_slam/kinect_identity_registrar_node.py`
- Verify: builds; pure payload-set logic unit-tested.

### Step 4: Unit tests (hardware-free)
- Action:
  - `test_led_payload.py`: add tests for the matrix-clear payload and the
    `_all_off` payload set (assert matrix clear + front/back/main off dicts).
  - New `test_registration_mode.py`: test a pure begin/end state helper
    (snapshot freeze + flag toggle, no ROS/freenect).
- Files: `src/aruco_slam/test/test_led_payload.py`,
  `src/aruco_slam/test/test_registration_mode.py`
- Verify: `colcon test` / direct pytest green; existing
  `test_identity_probe.py` + `test_led_payload.py` still pass.

### Step 5: Build + validate
- Commands:
  - `colcon build --packages-select aruco_slam`
  - `source install/setup.bash`
  - `python3 -m pytest src/aruco_slam/test/test_identity_probe.py
    src/aruco_slam/test/test_led_payload.py
    src/aruco_slam/test/test_registration_mode.py`

## Expected Outcomes
- During a registration pass: depth stream stopped, only RGB grabbed -> no
  packet corruption -> probes return real track_ids.
- Exactly ONE Sphero lit green at a time; the entire rest of the fleet (matrix +
  all LEDs) dark for the whole pass.
- After the pass, depth resumes; `_publish_identified()` publishes name-keyed
  poses unchanged.

## Potential Risks & Considerations
- libfreenect sync state: after `sync_stop()` the next `sync_get_video`/
  `sync_get_depth` re-inits that single stream. Must ensure the timer is gated
  OFF before begin returns so no depth grab races the video pass. Gating via the
  flag inside the mutually-exclusive timer group handles this.
- If `begin_registration` fails (service down), registrar should abort the pass
  rather than probe a corrupted concurrent stream.
- `end_registration` must run on every exit path (`finally`).
- Frozen positions assume Spheros truly stationary during the pass (stated safe).

## Testing Plan
- Hardware-free pytest for: lit-blob detection (unchanged), LED/matrix off
  payloads, begin/end registration state transition.
- User live-test: relaunch tracker + registrar, trigger
  `~/start_registration`, observe one green at a time and resolved track_ids.

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
