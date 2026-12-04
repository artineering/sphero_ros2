# Overhead tracking: no LED reading for crowded blobs (touching-pair identity swap)

**Created:** 2026-11-04T22:30:00
**Status:** Executed 2026-11-04 (not committed; live test first)
coding and testing while away; relayed by coordinator; no commit, live test first)

## Task Description
patrol_20261104_163022 replayed at track_rate_hz 30: SB-5B47 / SB-AAAD swap at t=56.4 s for 634
frames, never SUSPECT. Two unsplit touching blobs (~8 cm); one blob's LED search window
(led_search_px 30, square half-side) picks up the neighbour's LEDs; the false theta flips the
3-dof assignment cost.

## Detailed Plan
1. `overhead_tracker_node._camera_update`: an unsplit blob gets no LED reading when another blob's
   centre lies inside the union of the two search windows, i.e. Chebyshev distance
   max(|du|,|dv|) < led_search_px + point_sep_px/2 (revised from 2*led_search_px after replay: that cost cross 99.7->86% heading). Geometry: LEDs sit <= 22 px
   from the ball centre (< led_search_px), so a neighbour >= 2*search away cannot put its LEDs in
   this blob's window. No new param. Count suppressions in `_diag['led_crowded']`.
   First-LED consistency, offset estimator and association all see `None` -> nothing to change in
   track_manager.
2. Re-run the replay table; only if a swap remains, consider a minimal SUSPECT-on-LED-jump rule.
3. Launch args `track_rate_hz`, `led_color_space`, `publish_raw_jpeg` (defaults = yaml).
4. Test: two touching sim robots, each LED pair in the other's window, 30 Hz -> identities kept,
   crowded readings suppressed, isolated blob still read.
5. Build overhead_tracking only; pytest on ROS_DOMAIN_ID=79 before/after; replay table lockstep
   (kf nudge; cross/ring/return/patrol link_seed_csv; 60/30 hsv) + realtime ring 60 Hz hsv/bgr timing.

## Risks
- Robots driving side by side lose LED fixes (EKF carries theta); check heading% >= ~99%.
- Diagonal neighbours up to ~85 px are suppressed (square windows) -- conservative.
- Never domain 0, never /dev/video0, no commit.

## Approval Status
- [x] Parent plan approved by user; continuation relayed by coordinator
- [x] Executed 2026-11-04 (threshold revised to led_search_px + point_sep_px/2 = 43 px after replay)
