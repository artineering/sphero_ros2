# Kinect Track-ID ↔ Sphero Callsign Identity Registration (LED Probing)

**Created:** 2026-06-21T22:25:31Z
**Status:** Pending Approval

## Task Description
Build an "identity registration" workflow that binds the Kinect overhead tracker's
anonymous integer `track_id`s to deployed Sphero callsigns by lighting each Sphero's
8x8 LED matrix one at a time and observing which tracked blob lit up in the Kinect RGB
image. After binding, the kinect tracker can publish the existing name-keyed
`/localization/<name_safe>/position` contract, plugging depth tracking into the same
localization pipeline used by aruco/matrix/uwb. Registration re-runs on a "reset".

## Analysis (grounded in the repo)

### What already exists
- **Depth tracking pipeline** — `src/aruco_slam/aruco_slam/kinect_tracking.py`
  - `FreenectSource` has BOTH `get_depth()` (DEPTH_MM) and `get_video()` (RGB rgb8).
  - `Tracker.step()` produces `Track` objects with `.id` (monotonic int), `.confirmed`,
    and `.kf.pos` (mm, ground plane). `detect_blobs()` returns ground-plane (X,Y) in mm.
  - Tuned detector values the user found empirically (NOT the module defaults):
    `include_holes=False, height_min=50, min_area=120`, baseline at
    `~/kinect_arena_baseline.npy`.
- **Tracker node** — `src/aruco_slam/aruco_slam/kinect_tracker_node.py`
  - Owns the Freenect device. Publishes `/kinect_tracker/tracks` (PoseArray, cm,
    frame `kinect_overhead`) + `/kinect_tracker/tracks_meta` (String JSON).
  - Already has the identity seam: `self._track_id_to_name = {}` and a stubbed
    `_publish_identified()` whose docstring states the intended end state EXACTLY —
    publish `/localization/<name_safe>/position` (PoseStamped, cm, frame `field`),
    and the `kinect_overhead -> field` transform "belongs here (future FieldMapper
    reuse)." This plan fills that seam.
- **Standalone RGB node** — `kinect_rgb_node.py` (separate process, own device context).
  CONFIRMED CONSTRAINT: libfreenect sync API is a single shared device context; two
  device-owning processes conflict. So registration must NOT spawn a second device owner.
- **Sphero core LED matrix API** — `src/sphero_instance_controller/.../core/sphero/sphero.py`
  - `set_matrix(pattern=None, custom_matrix=<64 list>, red, green, blue, duration=0)`:
    iterates the 64-element matrix and calls `api.set_matrix_pixel(row,col,Color)` for
    every NON-ZERO entry. So a SOLID full-matrix color = pass `custom_matrix=[1]*64`
    (or any non-zero brightness) with the desired r/g/b. `clear_matrix()` blanks it.
  - IMPORTANT FINDING: there is currently NO "fill whole matrix with solid color" helper
    and NO stored "current matrix state." spherov2 cannot read the matrix back.
- **Matrix command transport** — device controller
  `sphero_instance_device_controller_node.py` subscribes `sphero/<name_safe>/matrix`
  (std_msgs/String JSON: `{pattern, matrix, red, green, blue, duration}`). Empty
  pattern + empty matrix routes to `clear_matrix()`. A node OTHER than the device
  controller can drive the matrix purely by publishing this topic — this is exactly
  how `matrix_slam_node.py` already assigns markers (`self.matrix_pubs[name] =
  create_publisher(String, f'sphero/{ns}/matrix', 10)`).
- **The closest existing analog** — `src/aruco_slam/aruco_slam/matrix_slam_node.py`
  ALREADY does "assign a matrix marker → detect it in an RGB image → publish
  `/localization/<name_safe>/position`," but for a wall/overhead RGB camera with a
  PERSISTENT per-robot (hue,fill) marker and a `FieldMapper` (`camera_to_field`,
  homography from corners). Our task differs: ONE Sphero lit at a time, transient,
  on the Kinect (depth gives position, RGB only confirms identity).
- **Roster of "available" Spheros / deploy** — `multirobot_webserver/.../multirobot_webapp.py`
  - `SpheroManager.add_spheros_batch(names)` is the batch-deploy path; it loops
    `add_sphero(name, tag_id)` which spawns a per-Sphero `sphero_instance_websocket_server.py`
    subprocess (or a remote worker via `sphero_worker_agent`). The set of deployed
    callsigns is `self.instances.keys()` and the `FleetNode.robots` map; these are the
    live "available Spheros." There is NO hard-coded master roster constant in code —
    callsigns are supplied by the operator (frontend) per the Sphero roster memo
    (SB-33E3/3660/1FA8/3AAC/DADB core set, etc.).
- **Existing "reset" concepts** — there is `sphero/<name>/reset_aim` (per-Sphero aim
  reset, NOT a fleet reset) and a positioning-source switch (`positioning_source`,
  `ALL_SOURCES`, single-active-publisher rule). There is NO existing
  "re-run identity registration" reset. We must DEFINE one.
- **Consumer contract** — `FleetNode.add_robot()` subscribes
  `/localization/<name_safe>/position` (PoseStamped, depth-10 VOLATILE). Whatever we
  publish there is consumed with no further wiring.

### Key implication
The tracker node ALREADY owns the only Freenect device context and already has the
identity seam. Therefore registration logic should live INSIDE the tracker node (so it
can grab synchronized depth+RGB from the device it already owns), exposed as a ROS2
service. This is the single cleanest answer to the device-access constraint.

---

## Decisions I want the user to confirm (flagged)

- **D1 — Probe orchestration owner.** I recommend the tracker node runs the device I/O
  and lit-blob detection, but a SEPARATE coordinator node drives the per-Sphero
  sequencing (set matrix → ask tracker "who lit up?" → revert). Rationale: the tracker
  node must NOT block its 30 Hz timer issuing BLE matrix commands and sleeping.
  Alternative: put everything in the tracker node on a background thread. **Confirm
  which you prefer** (see Step design; I default to the coordinator-node split).
- **D2 — Where matrix-revert state is captured.** spherov2 can't read the matrix back,
  so "revert to earlier display" can only restore a LAST-COMMANDED state, which nothing
  currently tracks. Options: (a) coordinator captures nothing and reverts each Sphero to
  the device controller's known startup display (the random-color `arrow_right`), or
  (b) we add last-commanded-matrix tracking in the device controller and expose a
  "snapshot/restore" so revert is faithful. **Recommend (a)** for first cut (simplest,
  matches "Simplicity First"); (b) is a follow-up. Confirm.
- **D3 — Reset trigger surface.** Recommend a new `std_srvs/Trigger` service
  `~/register_identities` (re-run) plus a JSON String status topic. Optionally a webserver
  button/endpoint later. Confirm whether reset must be operator-triggered only (button/CLI)
  or also auto-triggered (e.g. on positioning-source switch to kinect, or on fleet
  membership change). I default to operator-triggered + auto-invalidate-on-membership-change.
- **D4 — Probe color.** Recommend a single high-saturation probe color reused for every
  Sphero (e.g. pure green `(0,255,0)` or magenta), detected as "the blob whose RGB patch
  gained the most saturation/that-hue vs its pre-probe patch." One-at-a-time means we do
  NOT need distinct colors per Sphero. The task statement says "distinct color" — confirm
  whether you specifically want per-Sphero distinct colors (supported, marginally more
  robust if two probes overlap in time) or the simpler shared-probe-color approach.

---

## Detailed Plan

### Step 1: Add a "fill solid color" matrix capability (small, in core)
- Action: Add `set_matrix_color(red, green, blue)` to the Sphero core class that fills
  all 64 pixels (equivalently call existing `set_matrix(custom_matrix=[brightness]*64,...)`).
  Confirm `set_matrix_pixel` full-fill works on BOLT without per-pixel rate issues; if
  spherov2 exposes a faster full-frame call, prefer it.
- Files:
  - `src/sphero_instance_controller/sphero_instance_controller/core/sphero/sphero.py`
  - (transport already supports it: pass `matrix:[1]*64` over `sphero/<name>/matrix`,
    NO device-controller change needed — verify the existing `custom_matrix` path).
- Verify: publish `{"matrix":[1,...x64],"red":0,"green":255,"blue":0}` to
  `sphero/<name>/matrix`; the physical BOLT matrix turns solid green.
- Rationale: `set_matrix` currently only lights non-zero pixels from a named pattern;
  a solid fill is the probe primitive and doesn't exist yet.

### Step 2: Lit-blob detection inside the tracker node (RGB sampling + alignment)
- Action: In `kinect_tracker_node.py`, add a method that, given the current confirmed
  tracks, grabs ONE RGB frame via `self._source.get_video()` (same device, no second
  process) and returns, per `track_id`, a sampled RGB patch.
- RGB↔depth alignment (D-question 3): use **registered depth + a small RGB patch**.
  - Project each track's ground-plane (X,Y,z) back to a depth pixel (we already have
    `project()` in `kinect_tracking.py`).
  - Because color and depth sensors are physically offset, apply EITHER (a) libfreenect
    registered video (if available in this build) OR (b) a single calibrated constant
    (du,dv) pixel offset measured once, OR (c) sample an N×N RGB patch (e.g. 9×9) around
    the projected pixel and take a robust statistic. Recommend **(c) patch sampling**:
    one-Sphero-at-a-time makes the offset forgiving, and a patch tolerates a few-pixel
    misregistration. Make the offset (du,dv) and patch size node params with sane
    defaults so it can be tuned without code edits.
- Detection rule (D-question 4): capture a baseline RGB patch per track BEFORE lighting,
  then after lighting compute the per-track "probe-color response delta" (e.g. increase
  in the probe hue's HSV mask coverage, or saturation delta). The lit Sphero is
  `argmax(delta)` provided it clears a threshold; ambiguity/failure rules in Step 6.
- Files: `src/aruco_slam/aruco_slam/kinect_tracker_node.py`,
  helper detection logic in `kinect_tracking.py` (keep node thin, put pixel math in the
  importable module, consistent with how the repo already factors detection there).
- Verify: a unit/manual check that, with one blob lit green in a captured RGB frame, the
  detector returns that blob's track_id.

### Step 3: Registration service + status on the tracker node
- Action: Add to `kinect_tracker_node.py`:
  - Service `~/identify_probe` (custom srv, see below) — input: callsign + probe RGB;
    behavior: snapshot RGB baseline for all current tracks, then BLOCK for a short
    settle window while the caller has lit that Sphero (the caller lights it; this
    service just does the "look and tell me which track lit up" half). Returns the
    matched `track_id`, the response delta, and an ambiguity flag.
  - Service `~/commit_identities` (or include in the above) — sets
    `self._track_id_to_name` and activates `_publish_identified()`.
  - Service `~/reset_identities` (`std_srvs/Trigger`) — clears the map (invalidates).
  - Status topic `/kinect_tracker/identity` (std_msgs/String JSON: the current
    `{track_id: callsign}` map + per-track confidence + state machine phase).
- Rationale for keeping the "look" half in the tracker node: it is the device owner, so
  only it can grab synchronized depth+RGB without a second freenect context (D-question 2).
  The tracker node does NOT issue BLE matrix commands (it has no Sphero handles).
- Files: `src/aruco_slam/aruco_slam/kinect_tracker_node.py`.

### Step 4: New coordinator node that drives the sequence (D1 default)
- Action: Add `kinect_identity_registrar_node.py` to `aruco_slam`. It:
  1. Determines the deployed roster (subscribe `/sphero_fleet/robots` FleetState, or
     take a `callsigns` param) — these are the "available Spheros."
  2. (Deploy assumed already done by the webserver batch-deploy; the registrar does NOT
     deploy — it operates on already-connected Spheros. **Flag:** if you want the
     registrar to TRIGGER deploy, that crosses into the webserver; I'd keep deploy in
     the webserver and have the registrar only require them connected. Confirm.)
  3. For each callsign, one at a time:
     a. (D2) Optionally snapshot prior display (default: none; revert = restore startup
        arrow per D2 option (a)).
     b. Publish solid probe color to `sphero/<name_safe>/matrix` (Step 1 primitive).
     c. Call tracker `~/identify_probe(callsign, probe_rgb)`; receive matched track_id.
     d. Revert: publish the restore matrix command (clear + re-show the
        `arrow_right` startup pattern, or the snapshot from D2(b)).
     e. Record `track_id ↔ callsign`; on failure, record the failure reason (Step 6).
  4. After the loop, call tracker `~/commit_identities(map)` so the tracker starts
     publishing `/localization/<name>/position`.
  5. Publishes its own progress/status (String JSON) for the dashboard.
- Sequencing lives here (off the tracker's 30 Hz timer); uses a background thread or a
  rclpy timer state machine so it never blocks the executor.
- Files: NEW `src/aruco_slam/aruco_slam/kinect_identity_registrar_node.py`;
  register entry point in `src/aruco_slam/setup.py` console_scripts.

### Step 5: Activate `_publish_identified()` (the localization bridge)
- Action: Implement the already-stubbed `_publish_identified()` in `kinect_tracker_node.py`:
  for each confirmed track whose id is in `self._track_id_to_name`, publish PoseStamped on
  `/localization/<name_safe>/position` (cm). Add the `kinect_overhead -> field` transform.
- Transform choice: reuse the SAME field convention the other sources use. Two options:
  (a) if a `FieldMapper`-style homography/affine from `kinect_overhead` cm to `field` cm
  is available, apply it; (b) for a first cut, if the kinect arena is already set up so
  that `kinect_overhead` == `field` (same origin/orientation/units, cm), publish frame
  `field` directly. The node docstring already anticipates "(future FieldMapper reuse)."
  **Flag D5:** confirm whether the Kinect overhead frame is already coincident with the
  shared `field` frame or whether a calibration step (capture corner references) is
  required. I'll default to a node param for a 2D affine (offset+rotation+scale), identity
  by default, so it works coincident and is tunable later.
- Files: `src/aruco_slam/aruco_slam/kinect_tracker_node.py`.
- Verify: `ros2 topic echo /localization/<name>/position` shows poses once committed;
  `FleetNode` reflects positions in `/sphero_fleet/robots`.

### Step 6: Failure-mode handling (D-question 8)
- Define explicit outcomes the registrar records & publishes:
  - **No detectable blob for a Sphero** (offline / occluded / BLE drop / matrix unsupported):
    delta below threshold for all tracks → mark callsign `UNRESOLVED`, continue. Optional
    one retry with a longer settle window or a second probe color.
  - **Two blobs respond** (reflection / a previously-lit Sphero not fully reverted):
    two deltas above threshold → mark `AMBIGUOUS`, do not bind, continue; surfaced in status.
    Mitigation: enforce revert-before-next and a short inter-probe settle delay.
  - **track count != Sphero count:** report leftover unbound tracks (likely noise/people)
    and unbound callsigns; never force a 1:1 binding.
  - **Already-bound track re-lights:** last-writer policy + warn.
- All of the above are returned per-Sphero by `~/identify_probe` and aggregated into the
  registrar status topic so the dashboard/operator can see exactly what failed.

### Step 7: Reset hook (D-question 7 / D3)
- Action: "Reset" = re-run registration. Implement as:
  - Operator trigger: a `std_srvs/Trigger` on the registrar (`~/start_registration`) and
    a tracker `~/reset_identities` that clears the map (stops name-keyed publishing until
    re-committed).
  - Auto-invalidate: on FleetState membership change (a Sphero added/removed), the
    registrar marks the map stale and (optionally, per D3) auto re-runs.
- Optional later: a webserver endpoint/button (web_expert follow-up) that calls the
  registrar service — out of scope for this ROS2 plan unless you want it bundled.

### Step 8: Message / service definitions
- Add to `aruco_slam` (or `multirobot_msgs` — **flag D6:** `aruco_slam` is currently
  Python-only with no `msg/srv`; defining srv there means switching it to an
  ament_cmake-or-rosidl build. `multirobot_msgs` ALREADY builds interfaces, so I recommend
  defining the srv in `multirobot_msgs`). Proposed:
  - `IdentifyProbe.srv`:
    ```
    string callsign
    uint8 red
    uint8 green
    uint8 blue
    float32 settle_seconds
    ---
    bool matched
    int32 track_id          # valid iff matched
    float32 response_delta
    bool ambiguous
    string reason           # '', 'no_response', 'ambiguous', ...
    ```
  - `CommitIdentities.srv`: `string[] callsigns, int32[] track_ids --- bool ok`
  - Reuse `std_srvs/Trigger` for reset / start.
- Files: `src/multirobot_msgs/srv/*.srv`, `multirobot_msgs/CMakeLists.txt`,
  `package.xml`; add `multirobot_msgs` dep to `aruco_slam/package.xml`.

### Step 9: Launch + config
- Action: Extend `aruco_slam/launch/kinect_tracker.launch.py` (or a new
  `kinect_identity.launch.py`) to bring up tracker node (source=kinect, baseline path)
  + registrar node together, with params: probe color, settle seconds, RGB patch size,
  (du,dv) offset, field affine. Add a `config/kinect_identity.yaml`.
- Files: `src/aruco_slam/launch/`, `src/aruco_slam/config/`.

---

## Expected Outcomes
- A repeatable workflow: with Spheros already deployed, calling the registrar service
  lights each Sphero in turn, binds its `track_id`, reverts its display, and commits a
  `track_id ↔ callsign` map.
- The kinect tracker then publishes `/localization/<name_safe>/position` (PoseStamped,
  cm, frame `field`), consumed by the existing `FleetNode` with no extra wiring.
- A status topic exposing the current map + per-Sphero resolution state (resolved /
  unresolved / ambiguous).
- A reset service that re-runs registration and invalidates the prior map.

## Potential Risks & Considerations
- **Single freenect context**: hard constraint — registration RGB MUST be grabbed inside
  the tracker node (the device owner). Plan complies; do NOT add a second device process.
- **BLE matrix latency/throughput**: 64 per-pixel `set_matrix_pixel` calls per probe may
  be slow on BOLT; if so, use a faster full-frame spherov2 call or accept the settle time.
- **RGB/depth misregistration**: mitigated by patch sampling + one-at-a-time; may need a
  one-time (du,dv) calibration if the offset is large.
- **Revert fidelity (D2)**: without last-commanded-matrix tracking we can only restore a
  known default; faithful restore is a follow-up.
- **Frame coincidence (D5)**: if `kinect_overhead` ≠ `field`, a calibration affine is
  required before localization output is correct.
- **Glossy-shell holes**: the tuned detector (`include_holes=False`) must still produce a
  blob at each lit Sphero for RGB sampling; verify the empirical tuning holds under the
  probe lighting.

## Testing Plan
- Unit: lit-blob detector on a captured RGB frame with one known-lit blob → correct id.
- Manual (sim where possible, real Kinect for RGB): deploy 2–3 Spheros, run registrar,
  watch each light/revert in turn; `ros2 topic echo /kinect_tracker/identity`.
- Integration: after commit, `ros2 topic echo /localization/<name>/position` and confirm
  `/sphero_fleet/robots` shows positions; move a Sphero and confirm its named pose tracks.
- Failure modes: power off one Sphero mid-run → it reports `UNRESOLVED`, others bind.
- Reset: trigger reset, confirm map clears and re-runs.
- Per the project "test before commit" rule: build + report, then let the user live-test
  on the fleet before any commit.

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
