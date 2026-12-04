# Scan battery sweep (battery % + charging state)

**Created:** 2026-12-04T00:00:00Z
**Status:** Approved (relayed by coordinator: user said "go ahead"); backend implemented, live test pending

## Task Description
When the dashboard runs the device scan, also read every scanned (not-deployed)
Sphero's battery and whether it is actively charging. UI is web_expert's; this
plan covers the worker agent + webserver API only.

## Analysis
- Advertisements carry no battery data, so each robot needs a short BLE connect.
- spherov2 0.13.0 BOLT (toy/bolt.py) exposes `get_battery_voltage`,
  `get_battery_voltage_state`, `get_charger_state` (Power cid 31, marked
  "Untested" in the lib). It does NOT expose `get_battery_percentage` (only
  Mini/RVR). The existing controller (core/sphero/state.py
  update_battery_from_device) already falls back to a linear voltage map
  3.4 V = 0 % .. 4.1 V = 100 %; production `check_link` proves
  `Power.get_battery_voltage(toy)` (no proc) works on BOLT.
- Charging: `Power.get_charger_state` -> ChargerStates {0 unknown, 1
  not_charging, 2 charging, 3 charged}. Fallback: `Power.get_battery_state`
  (cid 4) -> BatteryStates {0 charged, 1 charging, 2 not_charging, 3 ok, 4 low,
  5 critical}. Neither is proven on BOLT; both are tried, `charging: null` if
  both fail. No proc target (same as the working voltage read).
- Connect with the raw `Toy` context manager, NOT SpheroEduAPI: EduAPI
  `__enter__` wakes + starts the sensor stream and `__exit__` puts the robot to
  sleep. The raw toy only connects, handshakes and closes.

## Detailed Plan

### Step 1: worker agent battery read (sphero_worker_agent)
- New `sphero_worker_agent/battery_read.py`: `voltage_to_pct`, `read_battery(name)`
  (find_toy 5 s, connect timeout 10 s, response timeout 3 s, always closes),
  `read_under_lock(name, lock_wait)` using `ble_scan.ble_lock` (same per-host flock
  as the controllers' connect phase) -> ('busy', None) | ('ok', dict).
- `agent.py`: `POST /battery {name}` -> 200 reading | 409 busy (lock held, or
  robot spawned on this worker) | 404 not found | 500 error. New
  `battery_fn` injection arg for tests.

### Step 2: webserver sweep job + cache (multirobot_webserver)
- New pure-logic `multirobot_webserver/battery_sweep.py`: `BatteryCache` (TTL
  120 s, errors never satisfy the cache) and `BatterySweep` (one thread per
  worker, serial within a worker, cancel flag checked between robots).
- `multirobot_webapp.py`: `_agent_battery(worker, name)`, `scan_nearby(...,
  battery=True)` starts a sweep of stale robots assigned to their
  `best_worker` and annotates every robot with battery fields;
  `GET /api/scan/battery` polls; `/api/scan?battery=0` opts out. A running
  sweep is cancelled when a deploy spawns a robot (`_add_sphero_remote`).

### Step 3: tests
- `sphero_worker_agent/test/test_battery.py` (route codes, lock busy, spawned
  skip, voltage map, charger fallbacks with a fake toy).
- `multirobot_webserver/test/test_battery_sweep.py` (cache TTL, per-worker
  serialisation, cancel, scan annotation, route).

### Step 4: build + test
```
colcon build --packages-select sphero_worker_agent multirobot_webserver
colcon test --packages-select sphero_worker_agent multirobot_webserver
colcon test-result --verbose
```

## Expected Outcomes
- Scan returns immediately as before (plus battery fields from cache); a sweep
  fills in battery % / charging over ~10-25 s per robot per worker, in parallel
  across workers. Re-scans within 120 s do not reconnect.

## Potential Risks & Considerations
- Connect to an idle BOLT may reset its sleep timer (keeps it awake longer);
  sleeping robots don't advertise and are never swept.
- Robots on a charging cradle may not advertise (BOLT usually sleeps on the
  cradle) -> they won't appear in the scan at all; nothing to read.
- Voltage reads high while charging -> battery_pct is inflated on a charger.
- `get_charger_state` is untested in spherov2 on BOLT; may return null.
- Deployed robots on the same host: the sweep holds the same flock as a
  controller connect, so it is at most one robot's connect-read-close (~<=30 s)
  ahead of any controller connect; deploy cancels the remaining sweep.
- A hung connect is bounded by bleak connect_timeout; the toy is always closed
  in `finally`.

## Testing Plan
- Unit tests above (hardware-free).
- Live (user): restart webserver + worker agents, scan with 4-8 idle robots,
  one on charger; check fields, check deployed robots unaffected.

## Approval Status
- [ ] Waiting for user approval
- [x] Approved (relayed)
- [x] Executed (backend; no commit)
