# Global-shutter overhead tracking — Milestone 1 (single-Sphero vertical slice)

**Created:** 2026-08-03T00:00:00
**Status:** Pending Approval

## Task Description
Port the Sphero overhead-tracking system from the Kinect v1 (RGB-D, depth-based
localization) to the new high-speed USB global-shutter camera (mono/color,
MJPG, `/dev/video0`, USB3 SuperSpeed). The global-shutter camera becomes the
SOLE overhead sensor; the depth-based localization core is retired.

Localization changes from depth-plane-RANSAC + ray/contact-point math to a
4-corner **homography** (image px → field cm) on the flat floor plane. Identity
(later milestones) moves from depth-blob binding to color-pattern binding at
registration, then position-continuity tracking. **Milestone 1** is a single-
Sphero end-to-end vertical slice: new camera source → mono blob detection →
homography → publish ONE Sphero's `/localization/<name_safe>/position`
(PoseStamped, field cm, 10 Hz). The multi-robot color-pattern identity is
explicitly deferred to later milestones, but M1's detection + tracking are
designed so that identity slots in cleanly.

Package/node names containing "kinect" are left as-is for M1 (renaming is
cosmetic and out of scope; flagged as later cleanup).

## Analysis (grounded in current working-tree code)
All paths under `src/kinect_field_tracking/kinect_field_tracking/` unless noted.
The tree has UNCOMMITTED WIP edits (`git diff --stat HEAD` shows detection.py,
field_tracker_node.py, launch, config, setup.py, tests modified); every anchor
below was read from the CURRENT on-disk state, and the plan builds on it.

### Reusable & clean (KEEP, sensor-agnostic downstream)
- **Source pull interface** — `sources.py` defines a duck-typed pull API
  `start / on_tick / latest_depth / latest_rgb / close`. `FreenectAsyncSource`
  (`sources.py:40`), `SimSource` (`sources.py:149`), factory
  `build_source(kind, ...)` (`sources.py:268`, branches `'kinect'`/`'sim'`).
- **Capture node** — `kinect_capture_node.py` is the ONLY hardware-touching
  process; ticks the source (`:96`) and publishes `~/rgb/image_raw` rgb8 +
  `~/depth/image_raw` 16UC1 (`:105`, `:119`). `source` param at `:45`.
- **Fusion** — `fusion.py` `FusionKF`/`FusionParams`; camera gives absolute
  (px,py), telemetry gives vel/ori/accel/gyro, predict-only on a missing blob.
  Pure, unit-clean (cm). Used at `field_tracker_node.py:1173`, `:1241`.
- **Association** — `tracking.py` `associate(pred_xy, meas_xy, gate)`
  (`tracking.py:14`), greedy NN under a distance gate. Pure, field-cm.
- **Registration bookkeeping** — `registration.py` (`select_targets`,
  `merge_registration_status`, `registration_status_payload`), imported at
  `field_tracker_node.py:945`. Pure.
- **OUTPUT CONTRACT (must not change)** — `/localization/<name_safe>/position`,
  `geometry_msgs/PoseStamped`, `frame_id='field'`, position in **cm**, 10 Hz.
  Published by `_publish_pose` (`field_tracker_node.py:1282`), pub created in
  `_pose_pub` (`:1212`). Consumed by the control stack: device controller
  `sphero_instance_device_controller_node.py:236-239`, task controller
  `sphero_instance_task_controller_node.py:949`. This slice's whole point is to
  keep this contract byte-for-byte identical.
- **State machine** — `field_tracker_node.py:90-93`
  `UNCALIBRATED → CALIBRATED → REGISTERING → TRACKING`. Structure stays; only
  internals swap (below).
- **Viz/TF** — corners Marker (`_publish_corners_marker:684`), field-frame
  MarkerArray in metres (`build_track_markers:217`), static TF broadcast
  (`_broadcast_static_tf:667`). Field-frame outputs are sensor-agnostic and stay.

### Must be REBUILT (the crux — all depth-dependent)
- **Detection is DEPTH heightmap subtraction** — `detection.py` `detect_blobs`
  (`detection.py:95`) segments foreground against a per-pixel empty-arena depth
  heightmap, including the Kinect-IR glossy-shell "hole" logic (`:128-130`).
  A mono camera has NO depth → this entire path is replaced by brightness/color
  blob detection.
- **`W, H = 640, 480` hardcoded** (`detection.py:19`) and canonical Kinect depth
  intrinsics baked in (`Intrinsics` defaults `detection.py:26-30`). Must be
  parameterized for 1920×1200 / 1280×720.
- **Localization is depth-plane RANSAC + ray/contact-point** — `geometry.py`
  `fit_plane_ransac` (`geometry.py:44`), `backproject_corner` (`:121`),
  `build_field_frame` (`:185`), `cam_mm_to_field_cm` (`:264`),
  `contact_point_cam_mm` (`:275`). Calibration `_run_calibration`
  (`field_tracker_node.py:718`) fits the ground plane in depth, back-projects
  RGB corners onto it, builds the `field` frame + 4×4 `T_field_from_cam`. ALL
  depth-dependent → replaced by a 3×3 homography image px → field cm. The code
  ALREADY flags the intended fix: `TODO(proper-fix): ... a homography from the
  RGB corners to the measured field dimensions` (`field_tracker_node.py:769-771`).
- **Registration binds a DEPTH blob** — `_probe_one` (`:1024`) detects depth
  blobs, projects them into RGB, lights one Sphero, matches the newly-bright RGB
  blob to a depth blob by overlap (`rgb_probe.py:33` `detect_lit_blobs`,
  `rgb_probe.py:69` `match_lit_depth_blob`), then `_lock_tracker` (`:1173`) maps
  the depth contact point to field cm. For M1 (single Sphero) this collapses to
  "bind the one detected blob"; the color-pattern rebinding is a later milestone.
- **Persistence stores plane + T** — `calibration.py` `CalibrationResult`
  serializes `plane{n,d}` + `T_field_from_cam` (`calibration.py:33-49`). The new
  artifact must store a 3×3 `H` (+ corner pixels + measured field dims) instead.

### Source-layer contract mismatch (must be resolved)
Today `latest_depth()` must return a depth frame in **mm**; the tracker's tick
(`field_tracker_node.py:1220`) and registration REQUIRE depth. A mono global-
shutter camera has none. The plan redefines the source/capture contract to
**RGB/mono-only** (`latest_depth()` returns `(None, ts)`), makes the tracker not
require depth, and adds a `V4L2Source` (OpenCV `cv2.VideoCapture` on
`/dev/video0`, MJPG, parameterized resolution/fps) implementing the pull
interface, plus a `build_source` branch `'v4l2'`.

### Orphaned code (do NOT build on)
- `scripts/kinect_sphero_tracker.py` imports a deprecated
  `aruco_slam.kinect_tracking` module — an older standalone prototype. The ROS
  package is the live code; ignore the script.

### Hardware facts (verified this session)
- `/dev/video0` exists, `crw-rw----+ root video` → access needs the `video`
  group. Camera verified modes: MJPG 1920×1200@120 fps, 1280×720@200 fps (USB3
  SuperSpeed, `uvcvideo`).

## Milestone Roadmap (brief)
- **M1 (this plan)** — single-Sphero vertical slice: `V4L2Source` → mono blob
  detection (resolution-parameterized) → 4-corner homography → publish ONE
  `/localization/<name>/position` at 10 Hz. Sim path preserved. Depth code left
  in place but unused on the v4l2 path (retired for real in M3).
- **M2** — multi-Sphero **color-pattern identity**: rebind the serial LED-probe
  registration to match the lit/patterned robot to a COLOR/BRIGHTNESS blob (not
  depth); steady-state = blob detection + `associate` + Kalman. Per-blob color
  features feed identity.
- **M3** — accuracy + cleanup: ball-height parallax correction and/or intrinsic
  undistortion if bench residuals demand it; DELETE the depth core
  (`FreenectAsyncSource`, depth `detect_blobs`, plane/ray geometry); optional
  package/node rename `kinect_* → overhead_*`.

## Detailed Plan for Milestone 1
Design keeps the capture node the ONLY hardware process and the tracker sensor-
agnostic. New pure modules mirror the existing pure-module pattern (detection /
geometry / calibration are all ROS-free and unit-tested).

### Step 1 — `V4L2Source` + RGB/mono-only source contract
- Add `V4L2Source` to `sources.py` implementing the SAME pull interface
  (`start / on_tick / latest_rgb / latest_depth / close`). Backend:
  `cv2.VideoCapture('/dev/video0', cv2.CAP_V4L2)`, set `CAP_PROP_FOURCC` to
  `MJPG`, `CAP_PROP_FRAME_WIDTH/HEIGHT`, `CAP_PROP_FPS` from params; a background
  grab thread caches the latest frame (uint8 HxWx3, BGR→RGB) under a lock with a
  `time.time()` acquisition stamp (mirrors `FreenectAsyncSource`'s cache idiom,
  `sources.py:93-107`). `latest_depth()` returns `(None, 0.0)` — mono has none.
- Add a `build_source` branch `'v4l2'` (`sources.py:268`) taking
  `device / width / height / fps`. Keep `'kinect'` and `'sim'` untouched.
- `SimSource` already renders an RGB frame (`get_video`, `sources.py:231`); no
  change needed for M1 beyond confirming its `latest_rgb()` path stands alone
  when depth is ignored. (Its `get_depth()` stays for the depth tests.)
- **Verify:** unit test constructs `build_source('v4l2', ...)` (skip cleanly if
  `/dev/video0` absent, mirroring `test_node_sim.py`'s skip idiom); assert the
  interface methods exist and `latest_depth()` is `(None, _)`. Sim RGB tick still
  returns a frame.

### Step 2 — Parameterize resolution (kill `W, H = 640, 480`)
- Replace the module constant `detection.py:19` with explicit width/height
  passed into the new mono detector (Step 4) and any sim rendering. Do NOT bake a
  new fixed resolution — thread `frame_width` / `frame_height` params from the
  node. `Intrinsics` (`detection.py:26`) is depth-only and unused on the v4l2
  path; leave it for the retained depth/sim tests, do not repurpose it.
- **Verify:** mono detector accepts arbitrary (W,H); an offline test runs it at
  1280×720 and at a small synthetic size with no hardcoded-640×480 assumption.

### Step 3 — Homography module (image px → field cm)
- New pure module `homography.py` (ROS-free, mirrors `geometry.py`):
  - `build_homography(corners_px_4, corners_field_cm_4)` → 3×3 `H` via
    `cv2.getPerspectiveTransform` (exactly 4 pts) or `cv2.findHomography`
    (robust if >4). Corner ORDER convention documented (e.g. TL,TR,BR,BL) so px
    and cm lists correspond.
  - `apply_homography(u, v, H)` → `(x_cm, y_cm)` (perspective divide).
  - Corner→field-cm helper: given measured `long_edge_cm` / `short_edge_cm` and
    the bottom-left origin convention (reuse the existing "origin = bottom-left in
    image space, +x long edge, +y short edge" convention from
    `geometry.build_field_frame`, `geometry.py:185`), emit the 4 field-cm corner
    coordinates so `/localization` cm values match the current frame definition.
- **Verify:** round-trip test — synthesize 4 corners, build `H`, map the corner
  pixels back and assert they land on the declared field-cm corners to < 1e-6;
  map an interior point and assert it lands inside the field rectangle.

### Step 4 — Mono blob detection
- New pure function (in `detection.py` alongside the retained depth code, or a
  small `detection_mono.py`): `detect_blobs_mono(frame_rgb, cfg) → [blob]` where
  each blob is `(u, v, area)` (pixel centroid + area). Method: threshold on
  brightness (and/or a color channel) → `cv2.connectedComponentsWithStats` →
  filter by `min_area`/`max_area` (resolution-parameterized). Uses the lit LED
  and/or the ball's bright appearance; global shutter means no motion smear.
- Design for identity slot-in (M2): return a per-blob dict that can later carry
  a mean-color / pattern feature without changing the call site — for M1 keep it
  minimal `(u, v, area)`.
- **Verify:** synthetic-frame test — render one bright disc, assert exactly one
  blob at its centroid ± a couple px; render two discs, assert two; blank frame
  → none.

### Step 5 — Calibration persistence for homography
- Extend `calibration.py`: a new dataclass (e.g. `HomographyCalibration`) or new
  fields storing the 3×3 `H`, `corners_px`, `corners_field_cm`, measured
  `long_edge_len_cm` / `short_edge_len_cm`, `frame_parent='field'`,
  `frame_child` (camera frame id). Keep `save_*`/`load_*` YAML idiom
  (`calibration.py:75-93`). This REPLACES `plane{n,d}` + `T_field_from_cam` on
  the v4l2 path. Persist OUTSIDE `install/` per the launch default-dir pattern
  (`launch:31`).
- **Verify:** save→load round-trip reconstructs `H` and corners exactly.

### Step 6 — Rewire `field_tracker_node` for the homography/mono path
Keep the state machine (`:90-93`), fusion, association, output, TF/markers.
Swap only calibration, detection, and the blob→field mapping.
- **Calibration (`_run_calibration`, `:718`)**: grab ONE mono frame; obtain the 4
  field-corner pixels via `manual_corners_px` (reuse the existing param idiom,
  `field_tracker_node.py:496-503`, `config:92`) as the M1 primary path;
  optionally fall back to `detect_field_rectangle` (`field_tracker_node.py:108`,
  which already runs on a color/gray image and is sensor-agnostic). Build `H`
  from the corner pixels + user-supplied measured field dims (Step 3). Persist,
  broadcast the field-corners Marker, set state `CALIBRATED`. Drop the depth
  frame collection + plane fit on this path.
- **Detection + mapping (`_tick`, `:1220`; `_blobs_to_field`, `:1232`)**: replace
  `detect_blobs(depth, ...)` with `detect_blobs_mono(rgb, ...)`; map each blob
  pixel with `apply_homography(u, v, H)` → field cm. Drop `contact_point_cam_mm`
  / `cam_mm_to_field_cm`. Everything after (`associate` → `FusionKF` →
  `_publish_pose` → markers) is UNCHANGED.
- **Registration (M1 = single Sphero, `_run_registration:944` / `_probe_one:1024`
  / `_lock_tracker:1173`)**: for one target, detect the mono blob and lock a
  `FusionKF` at its homography-mapped field cm. The serial LED-probe color match
  is DEFERRED (M2) — for M1 either skip the color confirmation (bind the single
  detected blob directly) or keep the LED-probe as a liveness check but match on
  the same mono blob. Keep `_lock_tracker`'s FusionKF init + `_pose_pub` wiring;
  only the "which blob" step changes. Structure the blob record so M2's color
  feature drops into the match without touching the lock/publish path.
- **TF (`_broadcast_static_tf`, `:667`)**: a homography gives no full 6-DoF camera
  pose. For M1, broadcast a NOMINAL static `field → overhead_camera` (identity or
  a fixed overhead height) purely for viz continuity — nothing downstream depends
  on the metric camera pose (Open Q4). `/localization` + markers stay in the
  `field` frame, unaffected.
- **Verify:** end-to-end sim test — inject a homography calibration + a locked
  tracker, feed a SimSource RGB frame into the tracker's cache, run one `_tick`,
  assert a finite `/localization` PoseStamped in field cm is published (mirrors
  `test_node_sim.py:126` `test_tick_publishes_pose_for_locked_tracker`,
  re-pointed at the mono path).

### Step 7 — Capture node: publish mono only on the v4l2 path
- `kinect_capture_node.py` `_tick` (`:96`): when `latest_depth()` is `None`, skip
  the depth publish (`:98-100`) and publish only `~/rgb/image_raw` (`:101-103`).
  Accept `source: v4l2` and pass device/resolution/fps into `build_source`
  (`:75`). No new hardware coupling — still the ONLY process touching the camera.
- **Verify:** launch with `source:=sim` still publishes both topics; a v4l2 smoke
  (if `/dev/video0` present) publishes rgb only; `ros2 topic hz` on the rgb topic
  shows frames.

### Step 8 — Config + launch
- `config/kinect_field_tracking.yaml`: add `source: v4l2` option and
  `camera_device` (`/dev/video0`), `frame_width`, `frame_height`, `fps` params
  (M1 operating point 1280×720@120, see Decision D3 — parameterized, not
  hardcoded). Add the homography artifact path + measured `long_edge_len_cm` /
  `short_edge_len_cm`; keep `manual_corners_px` (`config:92`) for the mono
  resolution. Keep the sim block for offline runs.
- `launch/kinect_field_tracking.launch.py`: add a `source` value `v4l2`; thread
  the camera + homography params; keep the persist-outside-`install/` default dir
  (`launch:31`).
- **Verify:** `ros2 launch ... source:=sim` and `source:=v4l2` both parse and
  bring up the two nodes; params resolve.

### Step 9 — Build + offline test pass
- `colcon build --packages-select kinect_field_tracking`; source install.
- Run the offline suite (Steps 1,3,4,5,6). `py_compile` the nodes.
- **Verify:** all offline/sim tests pass; nodes import; no regression on the
  retained sim path.

## Decisions
- **D1 — Pure homography for M1, no intrinsic undistortion (recommended).** A
  planar homography from raw pixels to field cm is EXACT for an ideal pinhole
  viewing a plane and ABSORBS modest lens distortion into the fit; the Spheros
  roll on the floor, so the floor plane is exact. Tradeoff: a homography is a
  global perspective map and CANNOT model true radial (barrel) distortion —
  wide-FOV machine-vision lenses can bow straight field edges, leaving a residual
  that grows toward the frame corners. M1 recommendation: go pure-homography, but
  during the bench pass ALSO capture a checkerboard set so that IF edge residuals
  exceed tolerance we can add `cv2.undistort` before the homography in M3.
  (This keeps M1 simple and defers calibration effort until measurement proves it
  necessary.)
- **D2 — Ball-height parallax: IGNORE for M1.** The homography is calibrated on
  the FLOOR plane (corners on the floor); a detected blob is the ball's TOP
  (~73 mm above the floor, radius 36.5 mm). A single perspective camera therefore
  places the blob slightly outward from the true floor contact, by an amount
  ∝ (ball_height / camera_height) × horizontal-offset-from-nadir. Near-overhead +
  a ~2 m mount makes this small (a few mm to ~1–2 cm at the field edge). M1
  ignores it; a simple radial correction (scale the mapped point toward the nadir
  by the height ratio) is a candidate for M2/M3. Exact handling is Open Q1.
- **D3 — M1 operating point 1280×720@120 fps (parameterized).** Balances latency
  and per-Sphero pixel detail: 720p at 120 fps gives low control latency and
  enough resolution to read color/blink identity patterns later, well within the
  camera's verified 1280×720@200 fps ceiling. 1920×1200@120 is available for a
  detail-first mode. NOT hardcoded — `frame_width/height/fps` params (Step 8).
- **D4 — Source contract becomes RGB/mono-only.** `latest_depth()` returns
  `(None, _)` on v4l2; the tracker must not require depth. This is the minimal
  contract change that lets one capture node serve kinect, sim, and v4l2.
- **D5 — Reuse the field-frame CONVENTION, not the depth MATH.** Field cm keep
  the existing "origin = bottom-left in image space, +x long edge, +y short edge"
  definition (`geometry.build_field_frame`) so `/localization` values and all
  downstream control-stack assumptions are unchanged; only the transform that
  produces them (homography vs plane+ray) changes.
- **D6 — Names unchanged for M1.** `kinect_field_tracking` package / node /
  topic names stay; renaming to `overhead_*` is deferred to M3 cleanup to keep
  M1's diff surgical and the launch/config/test churn minimal.

## Open Questions
1. **Parallax (D2).** Acceptable to ignore ball-height parallax for M1, or add
   the simple radial correction now? Needs the real camera mount height + field
   extent to size the worst-case edge error.
2. **Field dimensions + corners.** What are the measured field `long_edge_cm` /
   `short_edge_cm`, and do we set the 4 corner pixels via `manual_corners_px`
   (click in a captured frame) or trust `detect_field_rectangle` auto-detect for
   the mono frame? (Manual is the robust M1 default.)
3. **Registration for M1.** Skip the LED-probe color confirmation entirely for
   the single Sphero (bind the one detected blob), or keep the probe as a
   liveness/identity check even at N=1? (Affects how cleanly M2 color-identity
   slots in.)
4. **Camera TF.** Is a nominal `field → overhead_camera` static TF (identity /
   fixed height) acceptable for M1 viz, given a homography yields no metric camera
   pose? Anything downstream that needs the true camera extrinsic?
5. **Intrinsics fallback (D1).** Confirm we defer checkerboard intrinsic
   calibration to M3-conditional — i.e. only add `undistort` if bench edge
   residuals exceed tolerance.

## Testing Plan
### Offline (sim / unit — no hardware)
- **Homography round-trip:** synthetic 4 corners → `build_homography` →
  `apply_homography` maps corner pixels back to declared field-cm corners
  (< 1e-6); interior point lands inside the field rectangle. (Step 3)
- **Mono blob detection:** synthetic frames — one bright disc → one blob at
  centroid ± px; two discs → two; blank → none; runs at 1280×720 and a small
  size (no 640×480 assumption). (Steps 2, 4)
- **Calibration persistence:** `H` + corners save→load round-trip. (Step 5)
- **End-to-end sim:** SimSource RGB → `detect_blobs_mono` → `apply_homography`
  → PoseStamped, via one `_tick` with an injected calibration + locked tracker,
  asserting a finite field-cm `/localization` pose (re-pointed
  `test_node_sim.py:126`). (Step 6)
- **Source contract:** `V4L2Source.latest_depth()` is `(None, _)`; construction
  skips cleanly with no `/dev/video0`. (Step 1)

### Bench (real camera, single Sphero — no commit)
- Point the camera at the field; grant `video` group + confirm MJPG at the chosen
  fps on `/dev/video0` (`v4l2-ctl --list-formats-ext`).
- Set the 4 field corners (measure the field, set `manual_corners_px` + the edge
  lengths); call `~/calibrate`; confirm the corners Marker frames the field in
  Foxglove.
- Place one Sphero; register it; confirm `/localization/<name>/position` tracks
  it in cm as it rolls across the field (drive it via the control stack). Eyeball
  cm accuracy against a tape-measured position; note edge-vs-center residual to
  inform D1/D2.

## Risks & Considerations
- **`/dev/video0` access / MJPG negotiation.** Needs the `video` group; if
  OpenCV negotiates YUYV instead of MJPG the high fps collapses — pin FOURCC
  explicitly and verify with `ros2 topic hz`.
- **USB3 bandwidth / dropped frames.** 720p@120 MJPG is heavy; a busy USB bus or
  a non-SuperSpeed port drops frames. The tracker already dead-reckons on a
  missing blob (predict-only), so drops degrade gracefully, but bench-verify the
  real rate.
- **Homography residual at field edges (D1).** Lens distortion the homography
  cannot absorb shows as growing error toward the corners. Bench-measure; if it
  exceeds tolerance, M3 adds undistortion.
- **Parallax bias (D2).** A systematic outward offset ∝ ball-height / camera-
  height; small near-overhead but non-zero. Ignored in M1; sized at bench.
- **Depth code left in place (not deleted) in M1.** `FreenectAsyncSource`, depth
  `detect_blobs`, and plane/ray geometry remain but are unused on the v4l2 path —
  intentional, to keep M1 surgical and the sim/depth tests green. Full retirement
  is M3; until then the module carries dead-but-tested depth paths.
- **Single capture node, two contracts.** `latest_depth()` returning `None`
  must be handled everywhere it is consumed; audit `_tick`, registration, and
  baseline-capture paths so a `None` depth never crashes on the v4l2 source.
- **Output contract is load-bearing.** `/localization/<name_safe>/position`
  PoseStamped field-cm 10 Hz is consumed by the device controller
  (`:236-239`) and task controller (`:949`); the slice must keep it identical or
  the whole control stack breaks. Covered by the end-to-end sim assertion.
- **Layering.** Capture node stays the sole hardware process; the tracker stays
  sensor-agnostic downstream (project_control_stack_layering spirit for the
  sensing stack).

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
