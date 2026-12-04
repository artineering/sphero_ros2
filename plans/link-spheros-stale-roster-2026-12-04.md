# link_spheros: stale roster + all-or-nothing preflight

**Created:** 2026-12-04
**Status:** Approved (relayed by coordinator), Executed -- pending live fleet test, not committed

## Task Description
One dead robot (SB-7DA2, ble_lost) aborted /overhead_tracker_node/link_spheros for all 16.

## Analysis
1. overhead_tracker_node._on_fleet: `r.last_seen or now` made last_seen 0.0 read as fresh.
2. FleetNode 'status' was set to 'running' at add_robot and never changed (set_robot_status has no callers);
   last_seen 0.0 / link_state 'disconnected' were correct. Remove/re-add was not the cause.
3. _run_linking preflight aborted the whole registration if any target lacked subscribers.

## Detailed Plan
- A: _on_fleet stores r.last_seen as-is.
- B: _run_linking skips targets with no subscriber (reported in failed + message), aborts only if none remain;
  skipped robots excluded from '_targets' so a prior registration survives.
- C: multirobot_webapp.fleet_robot_status(entry, now) derives FleetRobot.status; drop static 'status' key;
  flag set_robot_status as dead code (not deleted).

## Testing Plan
- test_node_sim.py: test_link_skips_robots_without_subscribers (renamed), test_link_skip_keeps_prior_registration,
  test_link_not_started_when_no_target_has_subscribers, test_fleet_zero_last_seen_is_not_fresh
- test_fleet_node_status.py: parametrized test_fleet_robot_status
- colcon build/test --packages-select overhead_tracking multirobot_webserver; live fleet test before commit.

## Approval Status
- [x] Approved (via coordinator)
- [x] Executed (no commit)
