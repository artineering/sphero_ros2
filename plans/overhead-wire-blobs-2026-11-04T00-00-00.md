# Overhead tracking step 4: switch node detection to blobs.py + floor_map.py

**Created:** 2026-11-04T00:00:00
**Status:** Pending Approval. This is a sub-plan for step 4 of `overhead-tracking-blob-ekf-port-2026-11-04T00-00-00.md`.
Prepared read-only. Apply it only after the other agent's in-flight edits land (nudge linking and the `cmds.csv`
replay feed in the node, `camera.py`, the yaml and the launch file). Anchor edits on function names, not
line numbers.

## Task Description
Replace the template-pool detector and reference subtraction in `overhead_tracker_node.py` with
`blobs.detect` over a `FloorMap` threshold map. Keep the node's existing association: MotionKF, ROI claim,
innovation gate, frame-count miss ladder and `_reacquire`. TrackManager and the EKF arrive in steps 5 and 7.
Fix the sim so it renders a realistic floor, and update the tests.

## Analysis (measured, read-only)
- **Replay `recordings/kf_20261005_171405/raw.mjpeg`** (2457 frames) with the saved arena
  (`~/overhead_field/overhead_arena.yaml`, 2026-09-28, auto). Map from the first 5 frames took 0.58 s.
  In-ROI floor median 16.
  - Every 10th frame gives **10 blobs** (246/246 frames). Areas: median 785 px, p5 694, p95 911.
  - `detect` takes 4.2 ms at p50 and 5.3 ms at p95.
- **10 robots, not 9.** One robot sits on the top tape at px (525.5, 62.5) = field (36.6, **183.1**) cm,
  0.2 cm outside the 182.88 cm edge. I confirmed it is a robot on a crop of frame 0.
  - `blobs.detect` keeps it: its centroid is within the 25 px margin.
  - The node's `contains_cm(poly, x, y, arena_margin_cm=0.0)` would drop it in `~/detect_spheros`. In
    the tick it would be marked OUT_OF_ARENA. That is where "9" comes from. See decision D1.
  - Only SB-3660 and SB-418F move (nudges in `cmds.csv`). The other 8 are static.
- **Sim on the proposed floor `18 - 6*r2` + U[0,3) noise** (scratch check):
  - The in-ROI median is ~16 and the range is 7-19, which matches the real arena (19 mid, 8 corners).
  - Template robots rendered at `local_floor * (1 + 14*t)`: ball body ~4.5x, matrix ~8.7x, LEDs clip at
    255. That falls inside the real 3.4-5.6x.
  - Results:
    - 6/6 found, centroids exact to 0.1 px, areas 945-959 px
    - map built from a frame with robots on it: still 6/6
    - pair 40 px apart: 2 blobs
    - pair 34 or 20 px apart: one merged blob of ~1.6-2.1x area. Without `ref_area` there is no split
      (only 2 blobs). With `ref_area` it splits into 2 at about ±2 px.
    - lit robot (+90 inside the disc only): still 1 blob, area +10%
- **Today's sim (black floor, noise 0-2):**
  - `tmap` ends up at a flat 3 counts, so any pixel above noise counts as robot. Blobs then include the
    template's blurred skirt.
  - `set_lit` adds +90 to the whole 41x41 patch square. A lit robot becomes a 1681 px square, ~1.8x
    the median, and the frame median would split it whenever 3 or more blobs are present.
  - So the sim has to change even though most tests would still pass by accident.
- `test_detection_sim.py` belongs to `kinect_field_tracking`, not this package, and is untouched. The
  two-robot identity test is `test_node_sim.py::test_two_robots_do_not_swap_identity`.

## Decisions needed before applying
- **D1: `arena_margin_cm` 0.0 -> 5.0 (recommended).**
  - Why it was 0: template NCC scored rail speculars as robots (2026-08-29).
  - Ratio-3.2 blobs had 0% extra-blob frames on ~1,600 replay frames, and `blobs.detect` already
    enforces a 25 px polygon margin (~4.4 cm at 0.175 cm/px).
  - 5 cm makes the node's cm check agree with the detector, so the edge robot can be linked and tracked.
  - Keeping 0 means 9 visible robots in this recording, and an edge robot flips to OUT_OF_ARENA.
- **D2: delete `template.py` and `test_template.py` now (recommended, matching "retire templates").**
  The sim keeps its robot pattern by inlining `build_template` + `rotate` (~15 lines) into `camera.py`.
  - Alternative: keep `template.py` as sim-only until step 10.
- **D3: `~/detections` and the `~/detect_spheros` response.** Keep `score` and `angle` keys with `null`
  and add `area` (px) and `split` (bool). No consumer reads them: the Foxglove layout shows `state.data`
  raw, and nothing else subscribes.

## Detailed Plan

### Step 1: `overhead_tracker_node.py`, function by function

**Imports**
- Delete:
  - `from . import template as tmpl`
  - `from concurrent.futures import ThreadPoolExecutor, wait`
- Add:
  - `from . import blobs as bl`
  - `from .floor_map import FloorMap`
- Update the module docstring: the "rotation-bank template matcher on a thread pool" paragraph becomes
  "local-floor ratio blobs (`blobs.py`), threshold map maintained by `floor_map.py`".

**`TrackState`**
- Delete `last_angle` and `last_score`.
- Add:
  - `last_area: int = 0`
  - `last_split: bool = False`
  - `area_px: float = None`, the link-time ball area. Later this feeds `TrackManager.add_track(area_px=)`.

**`__init__`**
- Delete these attributes:
  - `_match_thresh`, `_min_bright`, `_min_blob_area`, `_pad_extra`, `_dilate_half`, `_detect_scale`
  - `_use_tmpl_heading`
  - the whole "template bank" block (`_tmpl`, `_bank`, `_tmpl_size`)
  - `_ref` and `_ref_path` together with their comment
  - the "match pool" block (`_match_workers`, `_pool`, `_match_timeout`)
  - the `~/capture_reference` `create_service`
- Keep:
  - `_ball_d` (ROI size, annotate, sim)
  - `_pt_sep` (LED pair min separation)
  - `_min_sep_px` (reacquire guard)
  - `_roi_mode` (pre-existing unused attribute; leave it)
- Add:
  ```python
  self._blob_min_area = int(gp('blob_min_area_px').value)
  self._blob_link_px = int(gp('blob_link_px').value)
  self._blob_margin = int(gp('blob_roi_margin_px').value)
  self._floor_ratio = float(gp('floor_ratio').value)
  self._floor_drift = float(gp('floor_drift_frac').value)
  self._floor_hold = float(gp('floor_drift_hold_sec').value)
  self._floor_frames = int(gp('floor_rebuild_frames').value)
  self._floor = None            # FloorMap; replaced (never mutated) when the ROI changes
  ```
- `_diag`:
  - `'match_ms'` -> `'detect_ms'`
  - drop `'pool_overrun'`
- Services: add `self.create_service(Trigger, '~/rebuild_floor', self._on_rebuild_floor, callback_group=self._service_group)`.
- Startup log line: drop `workers={workers}`.

**`_declare_params`**: see Step 2.

**Delete outright**: `_load_reference` (and its call at the end of `_startup_load`), `_on_capture_reference` and `_subtract_ref`.

**`_apply_arena(cal)`**: build a new FloorMap. Do not rebuild here, because `_startup_load` runs in
`__init__` before v4l2 has frames.
```python
shape = (cal.frame_height or self._height, cal.frame_width or self._width)
roi = bl.make_roi(cal.corners_px, shape, margin=self._blob_margin)
fm = FloorMap(roi, ratio=self._floor_ratio, drift_frac=self._floor_drift,
              drift_hold_sec=self._floor_hold)
with self._arena_lock:
    ...existing...
    self._floor = fm               # tick reads self._floor once per frame
```

**New `_rebuild_floor_now()`** (service thread only, as the FloorMap contract requires)
- Grab `self._floor_frames` frames with `_grab_fresh(1.0)` and drop any `None`.
- Return `(False, 'no camera frame')` when there are none.
- Otherwise `fm.rebuild(frames)` and return `(True, json.dumps(fm.state()))`.
- Callers:
  - `_on_detect_arena` after `_apply_arena`, so `~/detect_spheros` works immediately. On failure, log a
    warning only; the arena result stands.
  - `_run_blob_detect` when `fm.tmap is None`, for an auto-loaded arena with no tick yet.
  - `~/rebuild_floor`.

**New `_on_rebuild_floor(req, resp)`**
- With no arena: fail with `'no arena; call ~/detect_arena first'`.
- Otherwise return `_rebuild_floor_now()`.
- It is allowed in every state, including TRACKING: the old map stays in use until the swap.
- Docstring: use it after a lighting, gain or exposure change. Robots may stay on the floor, because the
  61 px opening removes them.

**New `_detect_blobs(gray, H)`** is the one px -> cm conversion point. It is used by the tick,
`_run_blob_detect`, `_measure_heading`, `_reacquire`, and the other agent's nudge linking.
```python
fm = self._floor
if fm is None or fm.tmap is None or gray is None:
    return []
raw = bl.detect(gray, fm.roi, fm.tmap, self._blob_min_area, self._blob_link_px,
                ref_area=self._ref_area())
if not raw:
    return []
cm = hg.apply_homography_many([b['Centroid'] for b in raw], H)
return [{'u': b['Centroid'][0], 'v': b['Centroid'][1], 'area': b['Area'],
         'split': b['Split'], 'x_cm': float(x), 'y_cm': float(y)}
        for b, (x, y) in zip(raw, cm)]
```
- The dict keys are chosen so that step 7 maps them one-to-one to
  `track_manager.Blob(x=x_cm, y=y_cm, area, split, theta)`.

**New `_ref_area()`**
- Return the median `area_px` of current tracks where it is set, else `None`. The `None` case falls back
  to the frame median, which needs 3 or more blobs.
- This is the same rule as `TrackManager.ref_area`.

**New `_observe_floor(gray, stamp)`** (tick thread)
```python
fm = self._floor
if fm is None or gray is None: return
if fm.tmap is None:
    fm.observe(gray, stamp); fm.start_rebuild()       # first map, lazily (startup/auto-load)
elif fm.observe(gray, stamp) and fm.start_rebuild():
    self.get_logger().info(f'floor drift {fm.level:.1f} vs {fm.ref_level:.1f}: rebuilding')
```

**`_camera_heading(bgr, u, v, spine_deg)` -> `_camera_heading(bgr, u, v)`**
- Return the LED-pair heading or `None`, and drop the `heading_from_spine` fallback. There is no spine
  angle any more; main-plan Heading row: "LED pair only".
- Update the docstring.

**`_measure_heading(u, v)`**
- Replace `tmpl.match_bank_at` with:
  ```python
  dets = self._detect_blobs(gray, H)
  b = min(dets, key=lambda d: math.hypot(d['u'] - u, d['v'] - v), default=None)
  if b is None or math.hypot(b['u'] - u, b['v'] - v) > self._link_tol_px:
      return None
  return self._camera_heading(self._latest_bgr(), b['u'], b['v'])
  ```
- Take `H` from `_arena_snapshot()`.

**`_run_blob_detect()`**
- Drop `_subtract_ref`.
- If `self._floor is None`, return `[], 'no arena'`. If `tmap is None`, call `_rebuild_floor_now()`.
- Call `dets = self._detect_blobs(gray, H)` and filter with `contains_cm(poly, x_cm, y_cm, self._arena_margin_cm)`.
- Sort by `area` descending (stable ids: biggest = most complete blob first) and cap at `max_robots`.
- Emit `{'id', 'u', 'v', 'area', 'split', 'score': None, 'angle': None, 'x_cm', 'y_cm'}` (u, v rounded to 0.1).
- The empty message becomes `f'no blobs (floor level={fm.level} ref={fm.ref_level} ratio={self._floor_ratio}; frame p50=.. p99=.. max=..)'`.
  `min_bright` is removed from it.

**`_run_linking`**
- `_lock_tracker(name, b['x_cm'], b['y_cm'])` becomes `_lock_tracker(name, b['x_cm'], b['y_cm'], b.get('area'))`.
- The post-probe `_link_leds_on` comment ("white panel is the bright square the template matches") is
  decision 1 / step 10. Leave it.
- **Nudge path (other agent):** any before/after detection it does must call `_detect_blobs(gray, H)`,
  not `tmpl.*` or `_run_blob_detect`. Its moved-blob pick works on `u`/`v` or `x_cm`/`y_cm` of these dicts.

**`_lock_tracker(name, x_cm, y_cm, area_px=None)`**: set `TrackState(..., area_px=area_px)`.

**`_tick()`**
- Move the frame fetch (`gray, stamp = self._latest_frame()`) and a call to `self._observe_floor(gray, stamp)`
  (only when `fresh`) **above** the `state not in (TRACKING, LINKING)` early return. The floor level is then
  tracked and the first map built in ARENA_READY and BLOBS_READY as well. Recompute `fresh` there.
- Replace `self._camera_update(self._subtract_ref(gray), ...)` with `self._camera_update(gray, ...)`.
- Rename the diag key `match_ms` to `detect_ms`.

**`_camera_update(gray, tracks, preds, cal, H, Hinv, poly)`**
- **T4:**
  - Replace `bright_components_scaled` and the `contains_px` filter with
    `t_det = time.time(); comps = self._detect_blobs(gray, H); t_det = time.time() - t_det`.
  - The detector already applies the polygon + margin rule.
- **T5:**
  - Drop the `roi_mod.degenerate(...)` check. It sized the template window; a clamped ROI can still hold a
    centroid.
  - Keep `t.roi` and `rects[t.name] = rect`.
- **T6:**
  - The claim reads `c['u'], c['v']` instead of `c[0], c[1]`.
  - The ROI claim and nearest-first exclusivity are unchanged.
- **T7:** delete the pool refinement block (futures/wait/pool_overrun).
- **T8:**
  - Iterate over `claimed.items()`: `c = comps[ci]`, `u, v, x_cm, y_cm = c['u'], c['v'], c['x_cm'], c['y_cm']`.
  - No `apply_homography` call; `x_cm`/`y_cm` are precomputed.
  - Keep the `contains_cm` OUT_OF_ARENA test and the innovation gate exactly as they are.
  - `accepted[tname] = c`.
- **Delete** the "exclusivity on the REFINED positions" loop. It existed because two template refinements
  could converge on one robot. Claims are now distinct blobs, and it compared `score`, which no longer exists.
- **Update loop:**
  - `t.last_px = (c['u'], c['v'])`, `t.last_area = c['area']`, `t.last_split = c['split']`.
  - `h = self._camera_heading(bgr, c['u'], c['v'])`.
  - Keep the `bgr = self._latest_bgr()` fetch here: it is the single colour touch point that step 6
    replaces with `color_decode`.
- **T9:** unchanged.
- **T10:** `self._reacquire(tracks, comps, taken, H, poly, accepted)`, with the `gray` argument dropped.
- Return `len(comps), t_det`.

**`_reacquire(tracks, comps, taken, H, poly, accepted)`**
- Free blobs use `c['u']`/`c['v']` for the `_min_sep_px` healthy-proximity guard.
- Drop `match_bank_at` and the score threshold.
- `meas` is `(c['x_cm'], c['y_cm'])` after `contains_cm`.
- On a match, set `last_px`, `last_area` and `last_split`. Drop `last_angle` and `last_score`.

**`_publish_tracks`**: in each `dets` entry, set `'angle': None` and `'score': None`, and add
`'area': int(t.last_area)` and `'split': bool(t.last_split)` (D3).

**`_render_dict`**
- Track entries get `'score': None` and `'angle': None`.
- Delete the `self._use_tmpl_heading` ternary.
- `annotate.draw_overlay` already skips the spine line when the angle is `None`, so `annotate.py` needs no
  code change.

**`_publish_state`**
- Delete `'workers'`.
- Add `'floor': None if fm is None else {**fm.state(), 'ratio': self._floor_ratio}`.
- In `tracks`, replace `score` and `angle` with `'area': t.last_area`.

**`destroy_node`**: delete the `self._pool.shutdown` try block.

### Step 2: params (node `_declare_params` and `config/overhead_tracking.yaml`)

**Removed** (node + yaml + yaml comments):
- `matrix_square_px`, `point_radius_px`, `bank_step_deg`, `match_thresh`
- `min_bright`, `min_blob_area`, `candidate_dilate_half_px`, `candidate_pad_px`, `detect_scale`
- `match_workers`, `match_timeout_sec`, `use_template_heading`

**Kept:**
- `ball_diameter_px` (ROI, annotate, sim)
- `point_sep_px` (LED pair min separation; it is physical, so the name stays)
- `led_*`, `max_robots`, `min_separation_px` (reacquire guard)

**New** (the node defaults must equal the yaml):

```yaml
    # ------------------------------------------------------------ detection
    # A robot is a blob brighter than floor_ratio x the LOCAL floor (61 px
    # opening of still frames, so robots and tape vanish from the map). Measured:
    # robots 3.4-5.6x, blue tape <= 2.75x, floor noise <= 2.5x. At 3.2 a
    # 1,600-frame replay had 0% extra-blob frames with no reference subtraction.
    floor_ratio: 3.2
    blob_roi_margin_px: 25              # arena polygon grown by this; centroid decides
    blob_min_area_px: 200               # robot ~700-900 px at 1920x1200; fragments join
    blob_link_px: 25                    # fragment -> nearest piece within this (< a robot)
    # Rebuild the map when the in-arena floor median drifts > frac for hold s
    # (room light / daylight). Also rebuilt by ~/detect_arena and ~/rebuild_floor.
    # Assumes fixed gain + manual exposure (v4l2_gain 120).
    floor_drift_frac: 0.20
    floor_drift_hold_sec: 2.0
    floor_rebuild_frames: 5             # frames medianed by ~/detect_arena, ~/rebuild_floor
```

**Changed** (D1):
```diff
-    arena_margin_cm: 0.0
+    arena_margin_cm: 5.0
```
Rewrite its comment: it now matches the detector's 25 px (~4.4 cm) margin. The rail-specular rationale
was a template-NCC artefact.

**Yaml section headers:** delete the `template geometry` block, keeping `ball_diameter_px` and
`point_sep_px` under a renamed `robot geometry` header. In the header comment, replace the
`track_rate_hz` "~5 ms mask + ~1 ms/robot over 4 cores" remark with "detect ~4-5 ms at 1920x1200". Do not
touch `track_rate_hz` or `publish_rate_hz` values; that is decision 3, which belongs to the other agent.

**Renamed:** none. The `min_blob_area` semantics changed (dilated components to full-res pixel area), so
it gets a new name instead of silently carrying 30.

**Launch:**
- No new arguments: the detection params come from the yaml.
- Docstring: add `~/rebuild_floor` to the operator workflow list.
- yaml header comment: add the service as well.

### Step 3: `camera.py` `SimOverheadSource` (realistic floor)
- `__init__(..., floor=18.0, floor_falloff=6.0, ...)` precomputes
  `self._floor = floor - floor_falloff * r2` (float32), where
  `r2 = ((x - W/2)/(W/2))**2 + ((y - H/2)/(H/2))**2`.
  - This gives 18 mid and 6 corners; with noise, the in-arena median is ~16 and the range is 7-19
    (measured).
- Add `self.gain = 1.0` and `set_gain(g)`. This is the room-brightness hook for drift tests and scales
  floor and robots together.
- `_render`:
  - `f = self._floor * self.gain + rng.random(...) * noise`
  - each robot: `val = base * (1 + 14 * r)` where `base = self._floor[patch] * self.gain`, written with
    `np.maximum` and finally rounded and clipped to uint8
  - lit robot: `val += 90 * (r > 0.05)`, inside the ball only. Today it brightens the whole 41x41 square.
- If D2 is accepted, inline `build_template` and `rotate` as private `_sim_pattern(ball_d)` and
  `_rotate(t, deg)` and drop `from . import template`.
- Update the docstring: "renders the robot pattern on an uneven ~16-count floor; robots scale with the
  local floor like the real ones (3.4-5.6x)".
- Keep `latest_gray` returning a fresh array per `on_tick`; FloorMap's no-copy buffer depends on it.
- Add `'floor', 'floor_falloff'` to the `build_source('sim')` allowed kwargs.
  - Node wiring is not needed: tests use defaults or poke `node._source.set_gain`.

### Step 4: delete orphans
- `template.py` and `test/test_template.py` (D2).
- `roi.degenerate` and `test_roi.py::test_degenerate_flags_windows_too_small_for_the_template`. The only
  caller was the template-size check.
- `heading.heading_from_spine` and its 3 tests in `test_heading.py`:
  - `test_spine_picks_the_end_away_from_the_back_led`
  - `test_spine_all_four_quadrants`
  - `test_v_axis_sign_is_not_mirrored`
  - Also fix the `heading.py` module docstring "Fallback" paragraph.
- `arena.contains_px` stays: it is a library function with its own test.
- `association.associate` stays: `_reacquire` still uses it.

### Step 5: tests

**What breaks, and why**
- `test_camera_sim.py::test_sim_frames_are_detected_by_the_real_matcher` imports `template`.
  - Rewrite it against blobs: sim 1280x720, n=5, seed=3; build
    `roi = make_roi(QUAD, shape); tmap = threshold_map([g], roi)` from the same frame (the opening removes
    robots); expect 5 blobs within 1 px of `s.positions`.
  - Use the `test_node_sim` QUAD, and pick sim positions inside it, e.g.
    `positions=[(300,300),(600,350),(900,400),(500,500),(1100,200)]`. Random seeds can land within 80 px
    of the frame border, outside the QUAD.
- `test_node_sim.py::test_detect_spheros_reports_brightness_when_empty` asserts `'min_bright'`. Change it
  to assert `'p50'` and `'ratio'`.
- `test_node_sim.py` module docstring: "renders real templates" becomes "renders robots on a realistic floor".
- Every test that would break on the black floor only by accident (lit-square split, skirt-inflated
  areas) is covered by Step 3, not by per-test changes.
- Expected unchanged, checked against the new semantics:
  - `test_blobs_outside_the_arena_are_dropped` (1265,700) and `test_out_of_arena_*` (1262,705): both
    are >60 px outside QUAD, beyond the 25 px margin, so detect drops them. The second still allows
    COASTING.
  - `test_max_robots_caps_the_snapshot`: 8 robots at >= 60 px spacing, none merge, cap at 3.
  - `test_two_robots_do_not_swap_identity`: at 590/610 the pair merges into one ~1.7x blob. With no
    `area_px` in the harness there is no split, the nearer track claims the midpoint and the other
    coasts. Sides are preserved.
  - `test_tick_locks_onto_the_true_position`: centroid error is < 0.1 px on the new sim.
  - `test_innovation_gate_*`, `test_miss_ladder_then_reacquire` (frame-count ladder unchanged in step 4),
    `test_camera_updates_suppressed_while_linking`, annotate and reset tests.
- `test_heading.py`, `test_roi.py`, `test_template.py`: per Step 4.

**New tests in `test_node_sim.py`**
- `test_detect_arena_builds_the_floor_map`: after `h.arena()`, `node._floor.tmap is not None` and
  `~/state` `floor.rebuild_count == 1`.
- `test_rebuild_floor_service`: before an arena, `_on_rebuild_floor` fails. After one it succeeds,
  `rebuild_count` goes up, and the message is JSON with `floor_level` around 16 ± 3.
- `test_floor_drift_triggers_background_rebuild`:
  - Params `floor_drift_hold_sec=0.05`; `h.arena()`; add one track; state TRACKING.
  - `node._source.set_gain(0.6)`; tick with `on_tick()` + a short sleep until `rebuild_count == 2`
    (bounded, 2 s).
  - Then the robot is still HEALTHY.
- `test_auto_loaded_arena_builds_map_lazily`: with `auto_load_arena=True` and no `detect_arena` call, a
  few `_tick()`s leave `_floor.tmap` not `None`. Wait on `busy`, because the rebuild runs in a thread.
- `test_touching_pair_splits_with_link_time_area`:
  - Call `cv2.setRNGSeed(0)` first (k-means++ seeding is random).
  - Positions (583,350) and (617,350), 34 px apart. In the scratch check these merged with no ref and
    split cleanly at about ±2 px with ref_area.
  - Lock both tracks with `area_px` = single-robot area (~950 on the sim).
  - One tick, then both are HEALTHY and each `last_px` is within 4 px of its own robot.
- `test_detections_keys_stable`: a `~/detections` payload has `score` and `angle` present and `None`, plus
  `area` > 0 and a `split` bool.

**New test in `test_camera_sim.py`**
- `test_sim_floor_is_uneven_and_realistic`: the in-QUAD median is 13-19 and centre minus corner is
  greater than 8 counts.

**Unchanged:** `test_blobs.py`, `test_floor_map.py`, `test_camera_replay.py`.

## Interaction with in-flight work (shape only; do not implement here)
- **Decision 3: frame-driven processing at 60/30 Hz.**
  - Per-frame work is now three calls with no tick-count state in them:
    1. `_observe_floor(gray, stamp)`
    2. `_detect_blobs(gray, H)`
    3. association on the dicts
  - When the frame callback replaces `_tick`, it calls these in order on each processed frame. At 30 Hz,
    observe only every 2nd frame; the FloorMap buffer is spaced by time, so that is fine.
  - The floor rebuild never runs on the processing thread: `start_rebuild` is a daemon thread and
    `rebuild()` runs only in service handlers.
  - `detect_ms` in `~/state` is the budget number for the 16.6 ms frame.
- **Step 3: raw-byte gray decode.**
  - Detection and FloorMap consume `gray` only.
  - Colour is touched in exactly one place, `_camera_heading` via `_latest_bgr()`, for accepted tracks
    only. Step 3 can then drop the per-frame BGR decode and step 6 can swap in
    `color_decode.led_heading` at that one call.
  - `imdecode(IMREAD_GRAYSCALE)` returns a fresh array, which satisfies FloorMap's no-copy buffer
    contract. A decoder that reuses an output buffer would silently corrupt map rebuilds, so state the
    contract in the step-3 code.
- **Lockstep replay.** Every `latest_gray()` call advances a frame. `_rebuild_floor_now` consumes
  `floor_rebuild_frames` frames from the replay. That is harmless, but it is why `~/detect_arena` during a
  lockstep replay skips ~5 frames.
- **Nudge linking (other agent).** Use `_detect_blobs`. Its `u`/`v`/`x_cm`/`y_cm`/`area` keys are the same
  ones `~/detect_spheros` stores.
- **Step 7 (TrackManager).** `_detect_blobs` dicts go to `Blob(d['x_cm'], d['y_cm'], d['area'], d['split'], theta)`,
  and `_ref_area()` becomes `TrackManager.ref_area`. Both are drop-in.

## Expected Outcomes
- The node detects with ratio blobs. No template, pool or reference code remains, and `~/capture_reference`
  is gone.
- `~/rebuild_floor` exists, auto-rebuild runs on drift, and `~/state.floor` reports the map.
- On replay of `kf_20261005_171405`, `~/detect_spheros` returns 10 blobs (or 9 with D1 rejected), and
  tick time is <= 12 ms.

## Potential Risks & Considerations
- **D1.** Widening `arena_margin_cm` re-admits anything within 5 cm outside the tape. Under ratio
  thresholding the rail did not produce blobs in replays, but check `~/detect_spheros` on the live
  arena once.
- **First map at startup comes from 1 buffered frame.** If a robot is lit or the camera is still
  settling exposure (controls apply 1.5 s after start), the map can be off.
  - The drift check corrects it after `floor_drift_hold_sec`.
  - `~/detect_arena` / `~/rebuild_floor` rebuild it explicitly.
  - Option: delay the lazy build until `_deferred_controls` has run. That is one flag; add it only if
    the live test shows the problem.
- **Merged pairs during tracking.** Without `area_px` on all tracks, 2-robot scenes never split. The
  frame median needs 3 or more blobs. Tracks linked via `_run_linking` get `area_px`. Tracks added
  elsewhere, such as the test harness, do not.
- **The exclusivity loop is removed.** If a k-means split ever returns two centroids on one robot, two
  tracks could each claim one. With `ref_area` set, k = round(area / ref) and a single robot is about 1x,
  so this does not happen in measurements.
- **Lost colour-free heading fallback.** Robots without a visible LED pair get no heading update.
  `last_heading` keeps its last value, as it does today when the back LED is missing.
- **Step-4 miss ladder is still frame-count** (step 7 makes it seconds), so at 60 Hz processing
  `max_consecutive_misses: 10` is 0.17 s. Do not change it here, but flag it to the decision-3 work.
- **Merge order.** The other agent is editing the same functions (`__init__`, `_declare_params`,
  `_tick`, the `build_source` call, the yaml). Re-read before applying. Conflicts are most likely in
  `_tick` (frame-driven rework) and the yaml rates block.

## Testing Plan / verify checklist
1. `colcon build --packages-select overhead_tracking && colcon test --packages-select overhead_tracking && colcon test-result --verbose`.
   All pass, including the new tests, and `test_template` is gone.
2. `grep -n "tmpl\|template\|_subtract_ref\|_ref_path\|capture_reference\|match_bank\|_pool" src/overhead_tracking/overhead_tracking/*.py`
   returns no hits, apart from comments meant to stay.
3. Replay:
   `ros2 launch overhead_tracking overhead_tracking.launch.py source:=replay replay_path:=recordings/kf_20261005_171405/raw.mjpeg`
   with the saved arena (auto-loaded from `~/overhead_field/overhead_arena.yaml`).
   - `ros2 topic echo --once /overhead_tracker_node/state` shows `floor.ref_level` around 16 and
     `rebuild_count >= 1` (lazy build).
   - `ros2 service call /overhead_tracker_node/rebuild_floor std_srvs/srv/Trigger` returns success, and
     `rebuild_count` goes up.
   - `ros2 service call /overhead_tracker_node/detect_spheros std_srvs/srv/Trigger` returns **10** blobs,
     areas ~690-910 px, `split: false`, `score`/`angle` null. With `arena_margin_cm: 0.0` it returns 9:
     the robot at (36.6, 183.1) cm is dropped.
   - Link with `link_method:=nudge` (other agent): SB-3660 and SB-418F lock. Through the run
     `~/state.diag.detect_ms` stays about 4-6 ms and `tick_ms` <= 12 ms, and the two moving tracks stay
     HEALTHY.
4. Live (user, before commit, per feedback_test_before_commit):
   - `~/detect_arena` then `~/detect_spheros` gives the count of robots on the mat and no rail blobs.
   - Dim the room lights and `~/state.floor.rebuild_count` increments within ~2 s.

## Approval Status
- [ ] Waiting for user approval (D1, D2, D3)
- [ ] Approved
- [ ] Executed

## Decisions (user, 2026-11-04)
- D1: yes -- `arena_margin_cm` 0.0 -> 5.0.
- D2: yes -- delete `template.py` + `test_template.py`; sim robot rendering moves into `camera.py`.
- D3: yes -- `~/detections` keeps `score`/`angle` as null, adds `area` and `split`.
