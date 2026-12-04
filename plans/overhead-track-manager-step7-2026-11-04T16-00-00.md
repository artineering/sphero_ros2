# Overhead tracking step 7: pure track manager (time-based misses, P-scaled gate, merges, crossings)

**Created:** 2026-11-04T16:00:00
**Status:** Executed (sub-task of the approved `overhead-tracking-blob-ekf-port-2026-11-04T00-00-00.md`, step 7, pure-Python part)

## Task Description
Port the node's per-track association (claim / exclusivity / miss ladder / reacquire) into a pure,
ROS-free tracker manager built on `ekf.HeadingEKF` + `ekf.CommandHistory`, with the upgrades listed in
the parent plan's "Not covered by prototypes" section. No node wiring (later step).

## Constraints
- New files only: `overhead_tracking/track_manager.py`, `test/test_track_manager.py`
  (`association.py` already exists and is imported by the node, so it is not reused as a name).
- No edits to existing files, no colcon, no camera, no ROS, no commit.

## Detailed Plan
### Step 1: `track_manager.py`
- `TrackManager(params)`; `add_track(name, t, xy, theta=None, area_px=None)`, `add_cmd(name, t, speed, heading)`,
  `step(t, blobs) -> {name: blob_index}`, `ref_area` (median link-time area -> `blobs.detect(ref_area=)`).
- Per frame: EKF predict from CommandHistory; P-scaled position gate (n-sigma on `pos_cov`, clamped
  [min, max] cm); greedy claim on Mahalanobis cost (pos + LED theta for unsplit blobs); pairwise swap
  check -> cheaper assignment, SUSPECT when the cost ratio is ambiguous; unsplit blob >= 1.3x ref claimed by
  two tracks -> both MERGED, coast, prediction clamped to one ball diameter of the blob; time ladder
  HEALTHY -> COASTING -> LOST (0.5 s) -> UNRESOLVED (+2 s); reacquire only on mutually unambiguous matches.
### Step 2: `test/test_track_manager.py` -- synthetic robots driven through HeadingEKF-compatible commands
  with lag: head-on / 90 deg crossings, touch + separate, close pass, 0.3 s / 1.0 s hide, three lost at
  once, 60 vs 30 Hz equivalence, identical robots without heading -> SUSPECT.
### Step 3: real-data replay (scratch script) over `recordings/kf_20261005_171405` and
  `recordings/motion_*`; report swaps / losses / SUSPECT time and touching events.

## Expected Outcomes
- Tests pass with `PYTHONPATH=src/overhead_tracking python3 -m pytest src/overhead_tracking/test/test_track_manager.py`.

## Potential Risks & Considerations
- `q_pos` (1000) was tuned for blind prediction error and is conservative, so the gate saturates fast and
  position-only crossing disambiguation is weaker than the real prediction error would allow.
- LED heading near a touching pair may come from the neighbour, so theta is not used for split blobs.

## Testing Plan
- pytest as above; replay script numbers in the report.

## Approval Status
- [x] Approved (parent plan, step 7)
- [x] Executed
