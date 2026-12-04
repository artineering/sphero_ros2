# Overhead tracking: wire HeadingEKF + TrackManager into the node (step 7 wiring)

**Created:** 2026-11-04T19:45:00
**Status:** Executed (wiring part of step 7 of the user-approved
`overhead-tracking-blob-ekf-port-2026-11-04T00-00-00.md`; decisions 2 and 3 there)

## Task Description
Replace the node's MotionKF / ROI claim / fixed gates / frame-count miss ladder / `_reacquire`
with one `TrackManager` (HeadingEKF + CommandHistory per robot), publish EKF heading in the pose
orientation and a per-robot heading offset, and validate on replays.

## Why
Live run `random_20261104_192540` (7 robots, speed 70): 7/7 blobs detected in 100 % of frames but
92 % of frames updated zero tracks -- prediction direction assumed aim offset 0, no command lag /
coast, fixed 15/25 cm gates.

## Detailed Plan
1. Node (`overhead_tracker_node.py`)
   - Delete T5-T9 of `_camera_update`, `_reacquire`, `associate` import, `TrackState`, MotionKF,
     `roi_mod` use, the predict loop in `_tick`, `/roll` + `/stop` subscriptions (`/motion_cmd` only).
   - `self._mgr = TrackManager(...)` under `_tracks_lock`; `_lock_tracker` -> `add_track`;
     `_on_motion_cmd` (live echo and replay cmds.csv) -> `add_cmd` + `HeadingOffsetEstimator.on_cmd`.
   - Per fresh TRACKING frame: `_detect_blobs` (ref_area = `mgr.ref_area`), LED heading for unsplit
     blobs via `_camera_heading`, `mgr.step(frame_stamp, blobs)`. Stale frames: publish only.
   - Publish: pose orientation = EKF yaw (identity until `theta_known`); `~/detections` same keys
     (+ `frame_stamp`), manager statuses; `~/state` manager states.
   - `/localization/<ns>/heading_offset` Float32 deg [0,360) transient-local depth 1, > 1 deg change,
     <= 1 Hz (frame time); reset on re-link, reset_aim (own + `sphero/<ns>/reset_aim` sub) and
     reconnect (`sphero/<ns>/status` connection_state -> 'connected').
   - Re-link -> `add_track` (clears suspect); `~/reset` -> new manager.
   - Replay-only `link_seed_csv`: link each robot to the detect_spheros blob nearest its first row in a
     track.csv (for recordings without a nudge phase).
2. Params: remove roi_*, max_consecutive_misses, lost_timeout_sec, reacquire_gate_cm,
   innovation_gate_cm, swap_suspect_n, min_separation_px, r_cam, q_vel, q_yaw (q_pos re-used with EKF
   meaning); add manager + EKF params with module defaults; yaml == node defaults.
3. `annotate.py` / `markers.py`: MERGED colour, drop OUT_OF_ARENA, unknown status not green.
4. Tests: update `test_node_sim.py`; add crossing, non-zero aim offset, heading-offset publish tests.
5. Build `--packages-select overhead_tracking`, pytest before/after.
6. Replays on ROS_DOMAIN_ID 79 (kill only own PIDs): kf_20261005_171405 (nudge) vs prototype tracks;
   patrol/cross/ring/return 11-04 (seeded) vs their track.csv.

## Risks
- A live node may run on domain 0: never touch domain 0, /dev/video0, or other processes.
- No commit: user live-tests first.

## Approval Status
- [x] Approved (parent plan; user approval relayed for this wiring step)
- [x] Executed 2026-11-04 (not committed; live fleet test first)
