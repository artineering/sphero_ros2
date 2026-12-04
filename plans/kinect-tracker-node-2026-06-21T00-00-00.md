# Kinect v1 Overhead Sphero Tracker ROS2 Node

**Created:** 2026-06-21T00:00:00Z
**Status:** Pending Approval

## Task Description
Add a ROS2 node that runs the existing Kinect v1 depth-tracking pipeline (currently a
standalone script, `scripts/kinect_sphero_tracker.py`) and publishes the tracked Sphero
ground-plane positions for the rest of the system to consume. Identity (track_id -> Sphero
name) is NOT solved yet — depth-only tracking is anonymous. The node publishes anonymous
track IDs + (x, y, vx, vy) now, with a clean seam for color-based identity later.

## Analysis

### Existing localization contract (the thing this must fit into)
Three positioning sources already publish a single shared contract. Verified in:
- `src/aruco_slam/aruco_slam/aruco_slam_node.py:91`
- `src/aruco_slam/aruco_slam/matrix_slam_node.py:144,302-309`
- `src/sphero_uwb_positioning/sphero_uwb_positioning/ble_position_node.py:174`
- Consumer: `src/multirobot_webserver/multirobot_webserver/multirobot_webapp.py:210,293`

The contract is exact and must be matched:
- **Topic:** `/localization/<name_safe>/position` where `name_safe = name.replace('-', '_')`.
- **Message type:** `geometry_msgs/PoseStamped`.
- **Fields:** `header.stamp` = node clock; `header.frame_id = 'field'`;
  `pose.position.x`, `pose.position.y` in **centimetres**; `pose.position.z = 0.0`;
  `pose.orientation.w = 1.0` (identity).
- **Units:** sources publish **cm**; the webserver divides by 100 to meters
  (`multirobot_webapp.py:300-301`, comment "Active positioning source publishes in cm").
- **Keying:** by Sphero **name**, source-agnostic — the webserver subscribes per name and
  takes whatever source is the active publisher.

### The identity problem (core design constraint)
The contract is **name-keyed**. The Kinect node produces **anonymous integer track IDs**.
It cannot publish onto `/localization/<name>/position` yet because it does not know which
track is which Sphero. Forcing it onto the name-keyed contract now would require a fake
track_id->name map and would conflict with the real aruco/matrix/uwb publishers for the same
names. So the node must publish on a **separate, source-specific topic namespace** now, and
gain a name mapping later (RGB color step) that lets it ALSO publish the shared contract
without redesign.

### Coordinate / units reconciliation
- Tracker works in **mm**, camera-frame back-projected to a ground plane `(X, Y)` (see
  `backproject`, `detect_blobs`). The tracker's X/Y are camera-centred (cx/cy subtracted),
  not arena-corner-referenced.
- The shared contract is **cm**, `frame_id='field'`, with `field` being the calibrated arena
  frame used by aruco/matrix (`FieldMapper`, corner-referenced, origin at a field corner).
- For the anonymous phase we cannot map into `field` (no calibration path for the Kinect yet).
  We define a node-local frame **`kinect_overhead`**: origin at the depth principal axis, axes
  = tracker X (right), tracker Y (down in image) on the ground plane, **published in cm** (mm
  -> cm = `/10.0`) for unit-consistency with the rest of the stack. A later affine
  `kinect_overhead -> field` calibration (paralleling `FieldMapper`) is the natural extension.

### Package choice
`aruco_slam` is the right home. Justification:
- It is already the **overhead-camera positioning package** and hosts two positioning-source
  nodes (`aruco_slam_node`, `matrix_slam_node`) that publish the identical localization
  contract. The Kinect tracker is a third camera-based positioning source — same role.
- It already depends on `rclpy`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `cv_bridge`
  (`package.xml:10-14`) — the Kinect node needs only `numpy` (already present) plus the
  optional `freenect` runtime import (lazy, like the script).
- It owns `FieldMapper`, which is exactly the calibration component the future
  `kinect_overhead -> field` mapping will reuse.
- A new package would duplicate the positioning-source role and split the overhead-vision code
  for no benefit. Rejected.

No new ROS message package is needed if we choose PoseArray (see Topic Design). `multirobot_msgs`
only has FleetState/FleetRobot and is the webserver aggregate, not a per-source contract — leave
it untouched.

## Detailed Plan

### Step 1: Refactor the script core into an importable module (no logic change)
- **Action:** Move the reusable, hardware-agnostic pipeline out of
  `scripts/kinect_sphero_tracker.py` into a new importable module inside the package, so the
  script AND the node import it. No duplication.
- **New file:** `src/aruco_slam/aruco_slam/kinect_tracking.py` containing, copied verbatim
  (behaviour-preserving):
  - `W, H` constants
  - `Intrinsics` dataclass + `backproject`, `project`
  - `Config` dataclass (all tracking tunables)
  - `KalmanFilter`, `Track`, `Tracker`, `_associate`
  - `detect_blobs`
  - `FreenectSource` (lazy `import freenect`), `SimSource`
  - `capture_baseline` helper
  - (Leave the OpenCV visualization `draw_topdown` / `_world_to_canvas` / `_color_for` and the
    argparse/`main` CLI in the script — node is headless and does not need them. The viz is
    script-only, so it stays script-only.)
- **Edit `scripts/kinect_sphero_tracker.py`:** delete the moved definitions and replace with
  `from aruco_slam.kinect_tracking import (Intrinsics, Config, Tracker, Track, detect_blobs,
  FreenectSource, SimSource, capture_baseline, W, H)`. Keep the viz + CLI in the script.
  - Files: `scripts/kinect_sphero_tracker.py` (after a built+sourced workspace, `aruco_slam`
    is importable; the script is run with the env sourced — confirm in Testing).
- **Verify:** `python3 scripts/kinect_sphero_tracker.py track --mode sim --headless
  --max-frames 30` still prints the same per-frame `confirmed_tracks` output it does today.
- **Rationale:** Single source of truth for the pipeline; the node is a thin ROS wrapper.

### Step 2: Write the ROS2 node
- **New file:** `src/aruco_slam/aruco_slam/kinect_tracker_node.py`.
- **Class:** `KinectTrackerNode(Node)`, node name `kinect_tracker_node`.
- **Parameters (declare_parameter):**
  - `source` (str, default `'sim'`): `'kinect' | 'sim'`. Degrades to sim with no hardware.
  - `baseline_path` (str, default `''`): path to a `.npy` empty-arena baseline. Required for
    `kinect`; ignored for `sim` (uses synthetic flat baseline).
  - `sim_spheres` (int, default `4`), `seed` (int, default `0`): sim-only.
  - `fx,fy,cx,cy` (double, defaults = canonical Kinect v1 values from `Intrinsics`).
  - Tracking tunables exposed as params, defaulting to `Config`: `height_min`, `height_max`,
    `include_holes`, `min_area`, `max_area`, `q`, `r`, `gate`, `min_hits`, `max_age`.
  - `publish_rate_hz` (double, default `30.0`).
  - `frame_id` (str, default `'kinect_overhead'`).
  - `mm_to_cm` is fixed (`/10.0`), not a param.
- **Construction:** build `Intrinsics` + `Config` from params; build source via the same
  branch logic as the script (`FreenectSource()` or `SimSource(...)`); load baseline
  (`np.load` for kinect, `source.baseline()` for sim); construct `Tracker`. If `source='kinect'`
  and `freenect` import fails, log a fatal error and fall back to sim with a loud warning
  (so headless test boxes never crash) — OR shut down cleanly; decision flagged for approval
  (see Open Questions).
- **Timer:** `create_timer(1.0/publish_rate_hz, self._tick)`.
- **`_tick`:** `depth = source.get_depth()` -> `detect_blobs(...)` -> `tracker.step(...)` ->
  for each **confirmed** track, convert pos mm->cm and publish (see Step 3).
- **Shutdown:** `destroy_node` override / try-finally `source.close()` so the Kinect USB
  handle and sim are released; standard `rclpy.shutdown()` in `main`.

### Step 3: Topic + message design (anonymous phase)
**Recommended:** a single aggregate topic, **not** per-track topics.

- **Primary topic:** `/kinect_tracker/tracks` of type **`geometry_msgs/PoseArray`**.
  - `header.stamp` = clock; `header.frame_id = <frame_id param>` (`kinect_overhead`).
  - One `Pose` per confirmed track: `position.x = X_mm/10.0` (cm), `position.y = Y_mm/10.0`,
    `position.z = 0.0`, `orientation.w = 1.0`.
  - **Track-ID + velocity sidecar:** PoseArray has no per-element id/velocity field. Publish a
    parallel **`std_msgs/String`** JSON on `/kinect_tracker/tracks_meta`:
    `[{"id": <int>, "x_cm": .., "y_cm": .., "vx_cm_s": .., "vy_cm_s": ..}, ...]` (same order as
    the PoseArray). This mirrors the existing diagnostic pattern in the repo
    (`/aruco_slam/all_markers` is a JSON `String`, `matrix_slam_node.py:151`), so it is an
    established convention here rather than a new scheme.
  - Velocity: KF velocity is **mm/frame**; convert to **cm/s** using `publish_rate_hz`
    (`vx_cm_s = vx_mm_per_frame * rate / 10.0`).
- **Why aggregate over per-track `/localization/...`:**
  - Track count is dynamic and IDs churn (new IDs on every re-acquire); per-track topics would
    create/destroy publishers constantly — ugly and racy.
  - The name-keyed `/localization/<name>/position` contract is reserved for **identified**
    sources. Publishing anonymous IDs there would collide with aruco/matrix/uwb and mislead the
    webserver (which keys by name). Keeping anonymous tracks on a separate namespace avoids
    polluting the shared contract.
- **Why PoseArray (not a new custom msg):** zero new message-package build, standard tooling
  (`ros2 topic echo`, foxglove, rviz PoseArray display) works out of the box, and the JSON
  sidecar carries id+velocity. A custom `KinectTracks[]{id,x,y,vx,vy}` msg would be cleaner but
  needs a new interface package + build wiring for a still-experimental, soon-to-be-replaced
  shape. Defer custom msg until identity lands; revisit then. (Decision flagged in Open
  Questions.)

### Step 4: Identity seam for later (RGB color) — design only, no code now
- Add a single private hook `self._track_id_to_name: Dict[int, str] = {}` (empty now) and a
  `_publish_identified()` method that is a **no-op while the map is empty**.
- When the color step lands, an RGB classifier fills `_track_id_to_name`; `_publish_identified`
  then publishes the **existing shared contract** `/localization/<name_safe>/position`
  (PoseStamped, cm, `frame_id='field'`) for each mapped track — identical to aruco/matrix. The
  anonymous PoseArray stays for debugging.
- The `kinect_overhead -> field` transform required at that point is the future `FieldMapper`
  reuse noted above. No structural change to the node — only the map gets populated and one
  publisher branch activates. This is the "no redesign" guarantee.

### Step 5: Packaging (setup.py / package.xml)
- **`src/aruco_slam/setup.py`:** add entry point
  `'kinect_tracker_node = aruco_slam.kinect_tracker_node:main'` to `console_scripts`
  (alongside the existing four).
- **`src/aruco_slam/package.xml`:** dependencies already cover `rclpy`, `std_msgs`,
  `geometry_msgs`. `numpy` is a Python runtime dep (already installed; add
  `<exec_depend>python3-numpy</exec_depend>` for correctness). `freenect` is NOT a rosdep key
  and is imported lazily — document it as an external system dep (libfreenect python3 wrapper),
  do not add to package.xml. No `cv_bridge`/`sensor_msgs` needed by the node (no image
  publishing in the anonymous phase) — but they are already declared, leave as-is.
- `kinect_tracking.py` lives under the `aruco_slam` python package dir, so `find_packages`
  picks it up automatically — no setup.py change for the module itself.

### Step 6: Launch file + config
- **New file:** `src/aruco_slam/launch/kinect_tracker.launch.py` (mirrors
  `matrix_positioning.launch.py`): a single `Node(package='aruco_slam',
  executable='kinect_tracker_node', name='kinect_tracker_node', output='screen',
  parameters=[config])`.
- **New file:** `src/aruco_slam/config/kinect_tracker.yaml` with `source: sim`,
  `sim_spheres: 4`, `publish_rate_hz: 30.0`, `frame_id: kinect_overhead`, and the tunables at
  `Config` defaults. (setup.py already globs `config/*.yaml` and `launch/*.launch.py`, so no
  setup.py change needed for these.)

### Step 7: Build + run
- Build: `colcon build --packages-select aruco_slam`
- Source: `source install/setup.bash`
- Run (sim, default): `ros2 run aruco_slam kinect_tracker_node`
- Run via launch: `ros2 launch aruco_slam kinect_tracker.launch.py`
- Run (real, later): `ros2 run aruco_slam kinect_tracker_node --ros-args -p source:=kinect -p
  baseline_path:=/path/baseline.npy` (baseline captured with the existing script
  `capture` command).

## Expected Outcomes
- `kinect_tracking.py` is the single home for the tracking pipeline; the script imports it and
  behaves identically.
- `kinect_tracker_node` runs at ~30 Hz in sim with no hardware and publishes:
  - `/kinect_tracker/tracks` (PoseArray, cm, frame `kinect_overhead`)
  - `/kinect_tracker/tracks_meta` (String JSON: id + x/y + vx/vy)
- Clean, documented seam to publish the shared `/localization/<name>/position` contract once
  RGB identity exists — no redesign required.

## Potential Risks & Considerations
- **freenect import on test box:** node defaults to `sim`; `kinect` mode lazy-imports freenect
  exactly like the script. Need approval on behaviour when `source=kinect` but freenect is
  missing (fall back to sim vs. fatal exit).
- **Units bug surface:** the rest of the stack is cm; tracker is mm. The mm->cm conversion is
  the single most error-prone line — covered by a Testing assertion below.
- **Track-ID churn:** IDs are not stable across occlusion/re-acquire. Acceptable for the
  anonymous phase; identity step replaces IDs with names.
- **Frame mismatch:** `kinect_overhead` is intentionally NOT `field`. Downstream consumers must
  not assume the Kinect topic is in `field` until the calibration step lands.
- **PoseArray vs custom msg:** if the team prefers a typed message now, that adds a new
  interface package + build — flagged below.

## Testing Plan (validates NOW, before the camera is mounted)
1. **Script parity (Step 1):** `python3 scripts/kinect_sphero_tracker.py track --mode sim
   --headless --max-frames 30` prints the same confirmed-track summary as before the refactor.
2. **Build:** `colcon build --packages-select aruco_slam` succeeds.
3. **Node smoke (sim):** `ros2 run aruco_slam kinect_tracker_node`; in another terminal:
   - `ros2 topic hz /kinect_tracker/tracks` ~= 30 Hz.
   - `ros2 topic echo /kinect_tracker/tracks` shows Poses with `frame_id: kinect_overhead`,
     z=0, identity orientation, and x/y in a plausible cm range (sim arena +/- ~110 cm).
   - `ros2 topic echo /kinect_tracker/tracks_meta` shows JSON with integer ids and vx/vy.
4. **Units check:** sim blob coords in `kinect_tracking` are mm in roughly +/- 900 mm; confirm
   published x/y are ~ +/- 90 cm (i.e. divided by 10), proving the mm->cm conversion.
5. **Launch:** `ros2 launch aruco_slam kinect_tracker.launch.py` brings the node up with the
   yaml config.
6. **(Hardware, deferred)** on rpi5-main with the Kinect: capture a baseline via the script,
   then run the node with `source:=kinect` and verify live tracks.

## Open Questions for Approval
1. **freenect-missing behaviour:** fall back to sim with a warning, or exit fatally? (Plan
   assumes fall-back-with-warning for test ergonomics.)
2. **Message shape:** accept `PoseArray + JSON String` sidecar now (recommended, zero new
   build), or invest in a typed `multirobot_msgs/KinectTracks` array up front?
3. **Frame name:** `kinect_overhead` acceptable as the interim frame_id?

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
