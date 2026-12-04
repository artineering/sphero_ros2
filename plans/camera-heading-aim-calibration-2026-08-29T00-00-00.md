# Camera-derived absolute heading + closed-loop aim calibration

**Created:** 2026-08-29T00:00:00
**Status:** Pending Approval

## Task Description

Give the overhead tracker an **absolute field heading** for every robot, measured
from the camera, and use it to calibrate each robot's aim in a closed loop during
registration — replacing the magnetometer compass path.

Three deliverables, in dependency order:

1. **Colour retention** — the tracker currently discards colour before anything
   downstream sees it. Keep the BGR frame alongside the gray one.
2. **Heading extraction** — the template match already yields the ball's *spine*
   (an axis, 0–180°, inherently ambiguous). Finding the **red back LED** and
   taking its bearing from the ball centre picks which end is the back, resolving
   the spine to a 0–360° field heading.
3. **Closed-loop aim calibration** — during `link_spheros` when `skip_compass` is
   false: command a heading, measure the achieved field heading from the camera,
   refine, iterate to convergence, then `reset_aim` so the robot's own heading
   frame agrees with the field frame.

The motivating consumer is a **control input** for the Kalman filter (`x = Fx +
Bu` with commanded velocity), which is only safe once the body→field heading
rotation is known. That work is scoped out of this plan but is the reason for it.

## Analysis (grounded in current working-tree code)

Paths under `src/overhead_tracking/overhead_tracking/` unless noted. Anchors read
from the current on-disk state at commit `1be3b6b`.

### The colour blocker

`camera.py` converts to gray inside the grab thread and never keeps the original:

- `V4L2Source` (`camera.py:33`), buffers `self._gray` / `self._stamp` (`:48–49`)
- `_grab_loop` (`:122`) does `gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)`
  (`:134`) then stores only `self._gray = gray` (`:139`)
- `latest_gray()` (`:199`) is the ONLY frame accessor
- `SimOverheadSource` (`:222`) mirrors the same shape (`:248`, `:303`)
- Node side: `_latest_frame` (`overhead_tracker_node.py:519`) → `latest_gray()`;
  `_grab_fresh` (`:524`) and `_grab_median` (`:536`) both return gray only

Every colour measurement recorded below was taken **outside** the node, on PNGs
captured by a standalone script. Nothing in the node can see hue today.

### What the template already gives us

- `build_template` (`template.py:39`) draws ball body 0.25, matrix square 0.55,
  and two point LEDs at 1.0 separated by `pt_sep`
- `bank` (`:60`) covers **0–180° only** — the docstring is explicit: *"the two
  point LEDs are indistinguishable in grayscale, so the pattern has 180 deg
  symmetry"*. This is precisely the ambiguity colour resolves.
- `match_bank_at` (`:114`) returns `(u, v, score, angle)`
- Config: `use_template_heading: false`, commented *"Template heading oscillates
  60-120 deg when the matrix is off, and the 15 deg bank quantises it regardless.
  Yaw comes from telemetry"* — and telemetry is now off (`fuse_telemetry: false`),
  so **nothing currently produces a usable heading at all**.

### LED control is already available

`core/sphero/sphero.py`:
- `set_led(r, g, b, led_type)` (`:79`) — `led_type` ∈ `{'main', 'front', 'back'}`,
  dispatching to `set_main_led` / `set_front_led` / `set_back_led`
- `roll(heading, speed, duration)` (`:146`)
- `set_heading(heading)` (`:205`) — rotates in place, no translation
- `reset_aim()` (`:296`) — resets heading **and position** to origin
- `calibrate_compass()` (`:328`) — blocking magnetometer spin, BOLT only

Device controller `led_callback` (`sphero_instance_device_controller_node.py:341`)
passes `type` straight through, so `{"type":"back","red":255,"green":0,"blue":0}`
on `/sphero/<ns>/led` works today. Topics `/sphero/<ns>/heading` and
`/sphero/<ns>/reset_aim` already exist.

### Registration stage this hooks into

- `_run_linking` (`overhead_tracker_node.py:806`) — serial per-robot loop
- `_probe_one` (`:855`) — LED probe, now reports a failure `reason`
- `_lock_tracker` (`:904`) — seeds `FusionKF(..., yaw0_deg=self._sensor_yaw_field(name))`,
  i.e. raw magnetometer yaw minus `body_to_field_yaw_offset` (currently 0.0)
- Params: `skip_compass_default: true` (`:426`), `compass_timeout_seconds: 25.0`
  (`:427`); `_compass_pubs` created at `:745`

## Measurements taken 2026-08-29 (basis for the design)

On `lit_raw.png`, one robot with LEDs lit, one dark:

| Observation | Value |
|---|---|
| Red back LED, direct hue search | px (659.2, 121.4), area 121, peak V 210 |
| Its bearing from the matched centre | **292°** |
| Template spine ends | 120° / 300° |
| Decision margin | **8° vs 172°** |
| Independent red→green heading | 116.0° |
| Green blob area | **418 px** (expected ~28 for a 6 px LED) |
| Unlit robot, both ends | saturation 26–29 → neutral, no colour |

Two findings that shape the design:

1. **Sampling at fixed offsets fails.** The red LED sat **22 px** from the matched
   centre where the template puts point LEDs at `pt_sep/2` = 13 px. A fixed-point
   sample at ±13 px found **0 red pixels at both ends**. A local *search* is
   required.
2. **Green is contaminated, red is clean.** The green front LED merges with the
   green-lit matrix into one 418 px blob whose centroid is pulled off the LED.
   Red stayed clean and separable. **Key on red only** — this also leaves the
   matrix colour unconstrained (only "not red" is required).

### Why this matters for the KF (motivation, not scope)

Simulated standing start, perfect camera measurement every frame, current tuning:

| Speed | Prediction error | First frame outside ROI |
|---|---|---|
| 50 cm/s | 9.0 cm | frame 11 |
| 100 cm/s | 18.0 cm | **frame 4 (~130 ms)** |
| 150 cm/s | 27.0 cm | frame 2 |

This reproduces the observed "tracks at 50, loses at 100" with a flawless camera,
so it is a filter-lag problem, not a detection problem. A control input removes
the lag, but only if the heading rotation is right: at a 15° heading error the
control input still helps; **at 45° it is worse than no control input at all**.
Hence heading calibration first.

Separately measured: `q_vel: 1.0` is badly mistuned. Raising it to ~1000 holds
the robot inside the ROI at all three speeds with no new plumbing. That is a
one-line change and should be treated as an independent quick win.

## Design decisions

**D1 — Key on the red (back) LED only.** One LED plus the spine is enough, it is
a one-bit decision with a huge margin (8° vs 172°), and it avoids the green/matrix
contamination entirely.

**D2 — Use the bearing, not the position.** Only "which end of the spine" matters,
so centroid precision is irrelevant and the 22-vs-13 px radius discrepancy is
harmless.

**D3 — Search, don't sample.** Look for a red-hued connected component within a
window around the ball centre (`sat ≥ 90`, `V ≥ 60`, hue < 25° or > 335°),
tuneable, rather than probing two fixed points.

**D4 — Converge pointing at the arena centre, `reset_aim` on a common reference.**
Aiming inward during rotation is the safe direction if a robot creeps. But
`reset_aim` while pointing at the centre makes heading-0 mean a *different field
direction for every robot*, since it depends on position — which would leave a
per-robot offset table, most of what the calibration was meant to remove. So:
converge on centre-pointing, then command the residual turn to a **shared field
reference** and `reset_aim` there. Every robot then shares one frame and
`body_to_field_yaw_offset` is 0 fleet-wide.

**D4a — The shared reference is heading 0 = field +x = LEFT-TO-RIGHT in the
camera image.** Confirmed against the live calibration in
`~/overhead_field/overhead_arena.yaml` rather than assumed:

    TL px( 259.8,   58.5) -> field(  0.00, 182.88) cm
    TR px(1681.5,   53.4) -> field(243.84, 182.88) cm
    BL px( 269.6, 1120.2) -> field(  0.00,   0.00) cm

TL→TR runs image left→right while field x goes 0 → 243.84, so **+x is
left-to-right**. TL→BL runs image top→bottom while field y goes 182.88 → 0, so
**+y is bottom-to-top** — image `v` grows downward, field `y` grows upward.

Consequences to hold to throughout:
- Headings are **counter-clockwise positive** in the field frame, 0–360°.
- Any bearing computed from pixel coordinates must **negate the v difference**:
  `atan2(-(v2 - v1), u2 - u1)`. This is the convention that produced the
  validated 116° reading; getting it backwards mirrors every heading about the
  x-axis and is the single easiest way to silently invert the whole scheme.
- A robot at heading 0 after `reset_aim` should drive from the left edge of the
  image toward the right edge. That is the acceptance test for step 4.

**D5 — Matching stays on gray.** Colour is sampled only at the handful of matched
robot centres, so the hot path is untouched. Cost is the retained BGR buffer
(~6.9 MB/frame vs 2.3 MB gray).

**D6 — Calibration is opt-in via the existing flag.** Runs when `skip_compass` is
false, replacing the magnetometer branch, bounded by `compass_timeout_seconds`.

## Implementation steps

### 1. Retain colour in the source
- `camera.py`: buffer `self._bgr` beside `self._gray` in `_grab_loop` (`:134–140`);
  add `latest_bgr()` next to `latest_gray()` (`:199`)
- Mirror in `SimOverheadSource` (`:222`) so sim tests still run — synthesise a
  red lobe at the correct end of each simulated robot
- Node: add `_latest_bgr()` beside `_latest_frame` (`:519`)
- **Verify:** sim tests pass unchanged; a live frame returns a 3-channel array
  with the same stamp as the gray one

### 2. New pure module `heading.py`
```
find_back_led(bgr, cx, cy, search_px, sat_min, val_min, hue_lo, hue_hi) -> (u,v,area) | None
absolute_heading(spine_deg, cx, cy, led_u, led_v) -> float   # 0-360
```
- No ROS, no node state — same shape as `roi.py` / `template.py`
- **Verify:** new `test_heading.py` with synthetic balls at known headings across
  all four quadrants, plus the 180° flip case, plus a no-LED case returning None.
  Assert the recorded real measurement reproduces: spine 120°, red bearing 292°
  → heading 120°

### 3. Wire heading into the tracker
- After `match_bank_at` in `_camera_update`, look up the back LED and compute
  absolute heading; store on `TrackState` beside `last_angle`
- Publish in `~/detections` (add `heading_deg`) and in `~/state`
- New params: `heading_from_led` (bool, default true), `led_search_px`,
  `led_sat_min`, `led_val_min`, `led_hue_lo`, `led_hue_hi`
- **Verify:** `ros2 topic echo ~/detections` shows a stable `heading_deg` on a
  stationary robot and a sensible one after a manual 90° rotation

### 4. Aim calibration stage in `link_spheros`
New helper called from `_run_linking` (`:806`) after a successful `_probe_one`,
only when `skip_compass` is false:
```
set front=green / back=red
loop (max N, bounded by compass_timeout_seconds):
    H_cam = camera heading          # step 3
    B     = bearing robot -> arena centre
    publish set_heading(B - offset_est) on /sphero/<ns>/heading
    settle
    H_cam' = camera heading
    offset_est = wrap(H_cam' - commanded)
    break when |wrap(H_cam' - B)| < tol
final: command residual turn to field 0deg (+x, left-to-right in image),
       publish /sphero/<ns>/reset_aim
record offset_est per robot; pass to _lock_tracker as yaw0
```
- New params: `aim_tolerance_deg` (~8, comfortably above the 15° bank quantisation
  after averaging), `aim_max_iterations` (~4), `aim_settle_seconds`
- Failure path mirrors `_probe_one`: log the reason (`no_led`, `no_convergence`,
  `timeout`), mark the robot, continue to the next — never abort the batch
- **Verify:** run on 2 robots first. Confirm each converges within the iteration
  cap; that post-`reset_aim` a commanded heading of 0 drives the robot **from the
  left of the image toward the right** (field +x) and 90° drives it toward the
  top of the image (field +y); and that a deliberately mis-aimed robot recovers.
  Driving the wrong way along an axis means the pixel→field bearing sign is
  flipped — see D4a.

### 5. Feed heading into the filter
- `_lock_tracker` (`:904`) seeds `yaw0_deg` from the **camera** heading rather
  than `_sensor_yaw_field`
- Set `body_to_field_yaw_offset` to 0 once all robots share the field frame
- **Verify:** `~/state` yaw agrees with the camera heading at rest

## Risks and open questions

- **Rotation may translate.** `set_heading` should spin in place, but Spheros
  creep. Centre-pointing during convergence bounds the damage; the camera also
  keeps tracking throughout, so drift is observable rather than silent.
- **`reset_aim` also zeroes device position.** Harmless while localization comes
  from the camera, but it is not heading-only — worth confirming nothing in the
  task controller depends on device odometry.
- **Registration time.** Per robot: rotate, settle, measure, ×2–4. With 12 robots
  this is minutes. Bounded by `aim_max_iterations` and the existing timeout.
- **All robots need LEDs lit for calibration.** Detection itself does not — that
  is unchanged and still works with LEDs off.
- **`tau = 0.15 s` in the control-input simulation is an assumption**, not a
  measurement. Before building `B@u`, measure the real spin-up: command a known
  roll, record `~/detections`, fit the velocity curve.
- **Hue thresholds are from one frame.** Validate across all 12 robots and both
  arena halves before trusting them; lighting is not uniform.

## Out of scope

- The Kalman **control input** itself (`B@u`) — separate plan, gated on this one
  and on the spin-up measurement
- The `q_vel` retune — independent one-line change, do it separately
- Replacing the LED probe in `link_spheros` with colour-based identity
- Any change to detection, which is currently 12/12 at 0.656–0.797
