# Overhead tracking: ReplaySource (step 1 of blob/EKF port)

**Created:** 2026-11-04T12:00:00
**Status:** Executed (step 1 of the user-approved `overhead-tracking-blob-ekf-port-2026-11-04T00-00-00.md`)

## Task Description
Let `overhead_tracker_node` run offline on recorded raw MJPEG files (`recordings/*/raw.mjpeg`).

## Detailed Plan
1. `camera.py`: `ReplaySource` -- mmap + offset index (split on FFD8FF, end at last FFD9 before the
   next start, truncated tail dropped); same decode as `V4L2Source` (imdecode colour -> gray);
   stamps from sibling `frames.csv` (`frame,t`, epoch s) else 1/`camera_fps`, re-based to wall
   clock at start; realtime pacing x `replay_rate` (skips to the due frame when behind, like a
   live camera); lockstep = one-slot prefetch, next frame promoted only when `latest_gray()` is
   called after the current one was handed out; EOF -> loop or hold last frame + log + `eof` in stats.
   Register in `build_source`.
2. Node: declare `replay_path`, `replay_rate`, `replay_loop`, `replay_lockstep`; pass to
   `build_source`; skip the stale/reopen check for a non-live source (EOF / slow lockstep would
   otherwise re-log + reopen every tick). yaml + launch args.
3. `test/test_camera_replay.py`: synthetic MJPEG with truncated tail; count, stamps w/ and w/o
   frames.csv, loop, EOF, lockstep.
4. Build (`colcon build --packages-select overhead_tracking` at workspace root), run on
   ROS_DOMAIN_ID=77 against `recordings/kf_20261005_171405/raw.mjpeg`, realtime + lockstep;
   read `~/state`; try `~/detect_arena`, `~/detect_spheros`.

## Risks
- Building installs the user's uncommitted node/annotate changes too (compatible per the plan).
- Lockstep stamps keep exact file dt, so a consumer slower than realtime lags wall clock.
- No `/dev/video0`, no `/sphero/*` publishing, no commit.

## Approval Status
- [x] Parent plan approved by user (decisions dated 2026-11-04)
- [x] Executed 2026-11-04 (not committed; awaiting user review)
