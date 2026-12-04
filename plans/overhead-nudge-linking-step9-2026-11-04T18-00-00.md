# Overhead tracking: nudge linking + replay cmds.csv feed (step 9 of blob/EKF port)

**Created:** 2026-11-04T18:00:00
**Status:** Executed (step 9 of the user-approved `overhead-tracking-blob-ekf-port-2026-11-04T00-00-00.md`, decision 6)

## Task Description
`link_method` = `probe` (default) | `nudge`, explicit, no fallback. Nudge identity: in a window where
exactly one robot is commanded to move (motion_cmd echoes live, the recorded cmds.csv on replay), the
one blob that moved is that robot. Replays feed cmds.csv through the motion_cmd handler, never ROS.

## Detailed Plan
1. `camera.py` ReplaySource: load sibling `cmds.csv` (t,robot,speed,heading) re-based with the
   frames.csv t[0] offset; deliver each command (in time order, once per loop pass) to
   `cmd_handler(robot, speed, heading, stamp)` when the frame whose stamp passes it becomes current
   (grab thread in realtime, the pulling caller in lockstep; delivery serialised, outside the frame
   lock). `robots` = callsigns in cmds.csv order. No frames.csv -> commands not loaded (cannot align).
2. `nudge.py` (new, pure): `NudgeWatch` (solo-window state machine over commands + frame stamps),
   `moved_blob` (exactly one blob gone / one new), `free_heading` (direction with most room from
   walls and other blobs).
3. Node: params `link_method`, `nudge_speed` (>= 50 enforced), `nudge_duration_sec`,
   `nudge_settle_sec`, `nudge_min_move_px`, `nudge_timeout_sec`. `_on_motion_cmd` (KF cache + nudge
   log) used by the motion_cmd subscription and the replay feed. Replay: per-robot IO is the pose
   publisher only (nothing to /sphero/*), targets from cmds.csv. `_run_linking` branches to
   `_nudge_link` (live: wait still, roll toward free space at >= 50 for ~0.5 s via a timer, watch;
   replay: watch the recorded nudges to EOF/deadline). Linked robots locked at their post-nudge
   position via `_lock_tracker`; others failed. No LED writes during nudges.
4. yaml + launch (`link_method` arg); tests: replay cmds feed, nudge.py, node nudge path with mocked
   publishers.
5. Build, test before/after, replay verification on ROS_DOMAIN_ID=77.

## Risks
- Live heading toward free space assumes aim offset 0 (same assumption as `_on_roll_cmd`); without
  aim calibration the actual direction is unknown. Live test needed before commit.
- Register srv has no field for a per-call method override; not changed (param only).

## Approval Status
- [x] Parent plan approved by user (decision 6 dated 2026-11-04)
- [x] Executed 2026-11-04 (not committed; live nudge needs a fleet test first)
