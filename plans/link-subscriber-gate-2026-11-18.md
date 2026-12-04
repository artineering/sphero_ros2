# Gate link_spheros on per-robot subscriber readiness

**Created:** 2026-11-18
**Status:** Executed (delegated with explicit implementation instructions; uncommitted, tracker not restarted)

## Task Description
"registration should not start until all subscribers are ready" -- overhead_tracker_node
link_spheros must not write LEDs / probe / nudge until every publisher the chosen link
path uses has matched a subscriber for every target.

## Detailed Plan
1. New param `link_subscriber_timeout_s` (default 10.0) in `_declare_params`, read in __init__, added to config/overhead_tracking.yaml linking section.
2. `_link_topics(skip_compass)`: led always (off/on/status colours); probe + aim (skip_compass false): heading, reset_aim; nudge: roll. compass/matrix never used by linking -> not gated.
3. `_wait_link_subscribers(targets, skip_compass)`: poll get_subscription_count() every 0.1 s on the service thread (time.sleep, like the probe) until all > 0 or timeout.
4. `_run_linking`: after `_ensure_robot_io`, skip in replay; on timeout return ([], targets, {'_targets': []}, msg) + WARN, no LED writes. LINKING state is entered only after the gate passes (moved from _on_link_spheros).
5. Tests in test/test_node_sim.py: all ready proceeds; never-ready fails with no LED publish & names robot/topics; replay skips gate. Existing link test given ready fake counts.
6. pytest + colcon build --packages-select overhead_tracking.

## Risks
- source=sim with no device controllers now fails link after the timeout (gate skipped only in replay, per requirement).
- Running tracker must be restarted to pick this up.
