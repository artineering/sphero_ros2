# Port the blob/EKF prototypes into overhead_tracking

Source prototypes: `scripts/blob_detect_timing.py`, `scripts/kf_replay.py`, `scripts/goto_target.py`
(commit 7ec4137), results in `doc/overhead_tracking_prototyping.md`. Builds on the uncommitted
working tree of `overhead_tracker_node.py` (motion_cmd subscription, heading-tip arrow) and
`annotate.py` (heading_tip arrow) -- both compatible.

## Current architecture (node)
| Stage | Where | Notes |
|---|---|---|
| Capture | `camera.py:123-151` `V4L2Source._grab_loop` | full BGR decode -> gray -> BGR copy; sources `v4l2`, `sim` only (`build_source :332`) |
| Detection | `_camera_update :1247`; `template.py:87` mask, `:114` template bank; `_run_blob_detect :811` | `min_bright`, `detect_scale`, `match_thresh`, `candidate_*`, `_subtract_ref :531` |
| Registration | `_run_linking :1038`, `_probe_one :1099`, `_lock_tracker :1156` | `~/detect_arena`, `~/detect_spheros`, `~/link_spheros` |
| Filter | `motion.py` `MotionKF`; `_tick :1186` (30 Hz); miss ladder `:1350`; `_reacquire :1390` | gates 15 / 25 cm, `max_consecutive_misses` 10 |
| Heading | `_camera_heading :603` -> `heading.py` | LED pair, else template spine |
| Publish | `_publish_tracks :1431`, `_publish_pose :1479` | `/localization/<ns>/position` + debug topics |

## Gaps
| Stage | Current -> new | Risk |
|---|---|---|
| Capture | BGR decode on 30 Hz tick -> raw MJPEG bytes + `imdecode(IMREAD_GRAYSCALE)` per frame | colour still needed for LEDs; copy bytes (cap buffer reuse) |
| Detection | templates + ref subtraction -> 3.2x local floor (61 px opening), ROI +25 px, findContours, fragment join, k-means split | loses template score/angle; split only fires with >=3 blobs (`blob_detect_timing.py:149`); sim renders on ~0 floor |
| Filter | 4-state KF, theta := latest cmd, no lag -> EKF [x,y,theta], v lagged 0.45 s, omega from delta-cmd capped 180 deg/s, LED theta update (wrapped) | tuned on SB-418F only |
| Heading | LED pair or spine -> LED pair only, EKF carries theta between fixes | fewer heading fixes |
| Association | keep node's ROI claim/exclusivity/gates (more robust than prototype's nearest-15 cm) | -- |

## Known bugs found
- `_on_roll_cmd` (`:900`) maps cmd heading to field as `-heading`, i.e. assumes heading offset 0.
  Only true after `_calibrate_aim`, which is skipped by default (`skip_compass_default: true`).
  The EKF sidesteps it: theta initialised from LEDs, only delta-cmd used.
- Each command is fed twice (`/roll` early, then the `/motion_cmd` echo). Use `/motion_cmd` only
  (covers roll, stop, `/fleet/policy`); the 0.45 s lag was fitted to echo timestamps.

## Stable interfaces
- `/localization/<ns>/position` PoseStamped, frame `field`, cm. Consumers: device controller
  (`:373`), task controller (`:949`), webserver (`multirobot_webapp.py:227`), Foxglove.
  Orientation currently w=1 and unread.
- Service names + Register srv; `~/detections` keys (score/angle -> blob-derived or null).
- Never run alongside `kinect_field_tracking` (same topic).

## Decisions
1. **Post-link LEDs (decided 2026-11-04):** front green, back red, matrix off.
   - Probing is unchanged: the white main panel stays the lit-diff signal during `_probe_one`.
   - In `_run_linking`'s post-probe loop (`:1088`), replace `_link_leds_on(name)` with a tracking
     state: `_set_led(name, 0, 0, 0)` (main black = one `set_main_led`, blanks the whole matrix
     incl. the connect-time arrow), then front `(0,255,0)`, back `(255,0,0)`.
   - Update the comment there: the white panel is no longer needed for the template.
   - Note: a BLE reconnect re-runs the device controller's connect path, which redraws the arrow
     matrix (`sphero_instance_device_controller_node.py:249`). Re-assert the tracking LEDs when a
     linked robot reconnects, or drop the arrow at connect.
2. **Heading in pose orientation (decided 2026-11-04): yes.**
   - `_publish_pose` (`overhead_tracker_node.py`, currently `orientation.w = 1.0`) takes the EKF theta:
     yaw about +z, field frame (CCW from +x, origin bottom-left): `z = sin(theta/2)`, `w = cos(theta/2)`.
   - Until a robot has a first LED heading fix, theta is unknown: keep identity (w=1) and say so in
     the docstring (or add a covariance-bearing msg later if consumers need to tell the difference).
   - Safe for consumers: none of the `/localization/*/position` subscribers read orientation (the
     `orientation` hits in sphero_instance_controller are the robot's IMU state, unrelated).
   - Foxglove pose display will show the arrow for free.
   - **Publish each robot's estimated heading offset (decided 2026-11-04): yes.**
     - Meaning: `field_heading = offset - cmd_heading` (Sphero headings clockwise), so a controller
       aims with `cmd = offset - desired_field_heading`. This is what `goto_target.py` calibrates by hand.
     - Topic `/localization/<ns>/heading_offset`, `std_msgs/Float32`, degrees in [0, 360), QoS
       transient-local depth 1 so late subscribers get the last value. Published only once estimated,
       then when it changes by > 1 deg (and at most ~1 Hz).
     - Estimate from LED heading measurements directly (not the EKF theta, which already contains
       the offset): sample `wrap(theta_LED + cmd_heading)` only when the cmd heading has been unchanged
       for >= 1.5 s (covers the ~1 s BLE latency) and the LED heading is valid; circular-mean init
       from the first ~20 samples, then low-gain update (0.02, as in goto_target).
     - Reset the estimate (stop publishing until re-estimated) on `reset_aim` / aim calibration and on
       BLE reconnect; the 5-10 deg run-to-run drift is why it is tracked continuously.
     - The EKF itself still uses delta-cmd only, so it does not depend on this estimate.
     - Verify: replay `kf_20261005_171405` -> offset for SB-418F stable within ~5 deg and matching the
       offset `goto_target.py` measured on 2026-10-05.
3. **Processing rate (decided 2026-11-04): every frame at 60 Hz by default, 30 Hz selectable by ROS param.**
   - Reuse the existing `track_rate_hz` param (node `:394`, yaml `:116`, today 30.0) rather than a
     new one: default -> 60, accepted values 60 or 30 only; anything else -> warn and fall back to 60.
   - Drive processing from frames, not a timer: replace the `_tick` / `_pump_source` timers (`:332-335`)
     with the source handing each frame to the processing thread. 60 -> every frame; 30 -> every 2nd
     frame (decimate by frame count, so each processed frame keeps its own capture stamp).
   - Everything time-dependent must use frame stamps, not tick counts, so both rates behave the same:
     EKF dt, miss ladder in seconds (see below), velocity estimates.
   - `publish_rate_hz` <= 0 keeps meaning "every processed frame". Note the node default is 10.0
     (`:395`) while the yaml sets 0.0 -- align them.
   - Camera stays at `camera_fps` 60 in both modes (30 Hz only skips processing, not capture).
   - Verify: replay at both rates; `~/state` reports ~60 / ~30 Hz processed; tick p95 <= 16 ms at 60.
4. **Reference subtraction (decided 2026-11-04): remove it.**
   - Evidence: replay of ~1,600 frames (4 runs, 5/10/12 robots) with the Sep 28 empty-arena reference:
     at ratio 3.2 the new detector has 0% extra-blob frames with or without subtraction (misses
     0-0.8% either way). Subtraction only matters at ratio ~2.4, which we don't use.
   - Delete: `self._ref` / `_ref_path` (`overhead_tracker_node.py:164-170`), `_load_reference` (`:493`)
     and its call (`:491`), `_on_capture_reference` + the `~/capture_reference` service (`:318`, `:507`),
     `_subtract_ref` (`:531`) and its two call sites (`:815`, `:1224`, pass `gray` straight through).
   - No other package, test or launch file references them. `~/overhead_field/overhead_reference.png`
     can stay on disk (harmless) or be deleted by hand.
   - The floor-map rebuild then triggers on `~/detect_arena`, the new `~/rebuild_floor`, and the
     auto brightness-drift check (not `~/capture_reference`).
5. **User frame (decided 2026-11-04): script-only.** The node keeps publishing the field frame
   (origin bottom-left, x along the long edge, CCW heading).
6. **Nudge linking (decided 2026-11-04): yes.**
   - New `link_method` param: `probe` (LED lit-diff, today's method) or `nudge` (`kf_replay.identify`:
     roll one robot at speed >= 50 for ~0.5 s, stop, pick the blob that moved).
   - Both are explicit options (decided 2026-11-04): ROS param `link_method` (default `probe`), plus an
     optional per-call override on `~/link_spheros` if the Register srv gains a field. No automatic
     fallback from one to the other; a robot that fails is reported failed. Replays need `nudge`.
   - Nudge rules: one robot at a time, speeds >= 50, no LED writes during the move, choose a heading
     toward free space, wait for still before the next robot, ~2 s per robot.

## Not covered by prototypes
- Split merged blobs from ball area learned at link time (x1.6), not the frame median.
- Crossings: tracks sharing a blob coast on EKF; on separation assign by Mahalanobis (pos + theta);
  ambiguous -> SUSPECT.
- Miss ladder in seconds (~0.5 s, not 10 frames = 0.17 s at 60 fps); reacquire gate grows with P.
- Floor-map rebuild: on `~/detect_arena`, `~/capture_reference`, new `~/rebuild_floor`, and auto when
  in-arena median drifts >20%. Off-tick. Assumes gain 120, manual exposure.
- 60 fps budget 16.6 ms: gray decode ~6 ms + detect 4-5.5 ms fit; colour decode for LEDs does not.
  Options: second decode thread (imdecode releases GIL), colour every Nth frame, IMREAD_REDUCED_COLOR_2.

## Steps
1. `ReplaySource` in `camera.py` (split MJPEG on FFD8FF, `frames.csv` stamps re-based to wall time,
   realtime/lockstep, loop, optional `cmds.csv` feed; launch `source:=replay replay_path:=`).
   Verify: node runs on `recordings/kf_20261005_171405`.
2. `blobs.py` (pure port). Verify: 12/12 on a recorded frame; replay of
   `overhead_20261005_145833.mjpeg` matches >99%.
3. Raw-byte capture + gray decode. Verify: decode <=7 ms, ~60 fps.
4. Swap detection, retire templates, fix sim + tests. Verify: `colcon test`, tick <=12 ms on replay.
5. `ekf.py` + `/motion_cmd` deque. Verify: replay innovation ~0.30 cm / 4.8 deg; 0.5 s blind ~4.4 cm.
6. LED colour strategy. Verify: LED heading >=95% frames, <=16 ms p95.
7. Time-based misses, P-scaled gate, area split, crossings. Verify: new crossing sim test.
8. Floor-map rebuild. Verify: replay at 0.7x brightness recovers.
9. Nudge `link_method`. Verify: replay links both robots.
10. Post-link LED change (decision 1), docs/config cleanup; live fleet test before committing.

## Later decisions / notes (2026-11-04)
- LED colour space is configurable for experiments: node param `led_color_space` = `hsv` (worker converts the
  whole half-res frame) | `bgr` (worker returns BGR, `find_led` converts per patch); passed to
  `ColorWorker(mode=...)`. Both give identical headings; pick by timing at the next lab visit.
- 16 lit robots at 60 Hz measured ~18 ms p95 on a quiet Pi (synthetic frames) -- over the 16.6 ms budget.
  Options, to decide after measuring with real robots + raw-byte capture: (1) run at 30 Hz via
  `track_rate_hz`, (2) pipeline the gray decode of frame N+1 on another thread (+1 frame latency),
  (3) local detection around predictions with a periodic full-frame pass.
- Live nudge test (2026-11-04, 7 robots): `nudge_duration_sec` 0.5 linked 5/7 (one robot never moved -- stop
  beat the ~0.6-1.1 s BLE start latency; one bumped neighbours in a tight cluster). 1.0 s with robots spread
  out linked 7/7, and all 7 links matched an LED-probe link of the same scene within 1 cm. Change the
  default to 1.0. Nudge direction is effectively random until the heading offset is known (2 robots went
  into the top wall); learn offset = moved direction + cmd from each nudge.
