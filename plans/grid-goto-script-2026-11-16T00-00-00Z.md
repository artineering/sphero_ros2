# grid_goto.py -- sequential 16-robot grid placement on the live overhead tracker

**Created:** 2026-11-16
**Status:** Executed (request relayed by the coordinator as an explicit build-and-hand-over task; nothing run on robots)

## Task Description
Driver script scripts/grid_goto.py: one robot at a time, current spot -> assigned grid target
(field frame, cm), closed loop on /localization/<ns>/position from the live overhead_tracker_node.

## Analysis
- Heading convention: field = offset - cmd, cmd = offset - phi (src/overhead_tracking/overhead_tracking/ekf.py
  HeadingOffsetEstimator docstring; scripts/goto_target.py docstring step 2; scripts/ring_goto.py).
- Offset source: latched Float32 /localization/<ns>/heading_offset (node estimator); else
  detections heading after roll(0,0) (offset = LED heading + cmd); else 0 (link-time aim zeroed on +x).
- Stopping: ring_goto.py SPEED 50, COAST_CM 42.9, LONG_CM 60, SHORT_FRAC 0.4, re-aim 0.5 s, 3 deg deadband.

## Detailed Plan
1. Write scripts/grid_goto.py (subscribe only to node topics, publish only /sphero/<ns>/roll during real runs).
2. Pure-function pytest in scratchpad (bearing/cmd conversion, segment clearance, stop rule).
3. --dry-run against live topics (no publishing).

## Risks
- Robots without LED heading fix rely on link-time aim (offset 0) plus a travel-direction guard.
- Coast after stop is ~43 cm at speed 50; the 9 cm proximity stop cannot cancel coast.

## Testing Plan
pytest of pure functions; dry-run shows 16 poses + headings.
