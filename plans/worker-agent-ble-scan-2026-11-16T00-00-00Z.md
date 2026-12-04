# Worker agent: GET /scan for advertising Spheros

**Created:** 2026-11-16T00:00:00Z
**Status:** Executed (not deployed)

## Task Description
Add `GET /scan?duration=<s>` to the per-Pi worker agent (`sphero_worker_agent`) so the
dashboard can list Spheros currently advertising over BLE on each worker. The scan must
take the same per-host BLE flock the device controllers use for scan+connect, and must not
block forever. The web agent builds the webserver/dashboard side against the contract below.

Contract (unchanged except the clarification in "Contract notes"):
```
GET /scan?duration=<seconds, default 4, clamp 1-10>
200 {"worker": "<name>", "duration_s": 4.0,
     "robots": [{"name": "SB-3660", "address": "C1:..:60", "rssi": -61}, ...]}
409 {"worker": "...", "busy": true, "error": "BLE connect in progress"}
500 {"worker": "...", "error": "<message>"}
```
Same bearer-token auth as every other route (401 without it). Robots de-duplicated by name,
strongest RSSI kept, sorted by RSSI descending.

## Analysis

### Facts checked on the workers (read-only ssh to 10.0.0.11-14)
- All four: spherov2 0.13.0 (user site-packages), bleak 0.21.1, flask 3.0.2.
- Hostnames are `rpi4-node01` .. `rpi4-node04`, identical to the `name` fields in
  `multirobot_webserver/config/workers.yaml`.
- Service: `KillMode=mixed`, `TimeoutStopSec=30`, no `PrivateTmp`, cgroup
  `/system.slice/sphero-worker-agent.service`, runs `ros2 run sphero_worker_agent agent`
  from `/home/svaghela/sphero_ros2/install` (copy install, not symlink).

### Contract notes (flag for coordinator / web agent)
1. **`worker` field:** the contract says "worker name as already reported by /status or
   /health", but today neither route reports a name (`/health` -> `{"status":"ok"}`,
   `/status` -> `{"spheros":[...],"count":N}`). The agent has no notion of its worker name.
   Plan: use `socket.gethostname()`, which matches workers.yaml on all four Pis. I will also
   add the same `"worker"` key to `/health` and `/status` (additive; the webserver's
   `/status` consumer only reads `spheros`/`count`). If you'd rather not touch those two
   routes, drop Step 3b. The web agent should key results by the worker it called rather
   than trust this string.
2. **Response latency:** worst case is lock wait (duration+5) + scan (duration) + ~1 s,
   about 26 s at duration=10. The webserver's HTTP timeout for /scan needs to be at least
   `2*duration + 7` s.
3. A connected Sphero stops advertising, so robots already in the fleet won't appear in
   the scan. That's the behaviour the dashboard wants.

### Scan library choice: bleak directly, spherov2 only for name prefixes
- `spherov2.scanner.find_toys` returns `Toy` objects wrapping `BLEDevice`. RSSI is only
  reachable through `BLEDevice.rssi`, which bleak 0.21 deprecates (it warns), and there's
  no public accessor for it on `Toy`.
- `bleak.BleakScanner.discover(timeout=d, return_adv=True)` is available on 0.21.1
  (checked) and returns `{addr: (BLEDevice, AdvertisementData)}`, with `adv.rssi` and
  `adv.local_name`. spherov2's own `BleakAdapter.scan_toys` makes this same call, so the
  adapter behaviour is identical.
- Name filter: build the prefixes from `spherov2.scanner.all_toys()`, taking each
  `toy_type.prefix or toy_type.filter_prefix`, which gives
  `SB-, BB-, GB-, SM-, 2B-, D2-, Q5-, RV-, SK-, Sphero`. That's one line and matches what
  find_toys would accept. If the spherov2 import fails, fall back to the static tuple above.
- Run it with `asyncio.run(...)` inside the Flask request thread, which has no running
  loop. Imports are lazy so the agent still starts and the tests run without BLE.

### Lock reuse: same lockfile and flock semantics, not an import
- `ble_connect_lock()` lives in `sphero_instance_device_controller_node.py`. Importing it
  pulls in rclpy, ROS msgs and spherov2, and runs `apply_collision_patch()` as an import
  side effect. That's too heavy and side-effectful for the agent.
- Its semantics are also wrong for the scan: after 90 s it **proceeds without the lock**,
  but the scan must give up and return 409.
- Plan: the agent uses the same lockfile (`SPHERO_BLE_CONNECT_LOCK` env, default
  `/tmp/sphero_ble_connect.lock`) and the same primitive
  (`fcntl.flock(LOCK_EX|LOCK_NB)` polled every 0.25 s). On timeout it returns
  "not acquired" instead of proceeding. The lock is always released with `LOCK_UN` and the
  fd closed. A comment cross-references the controller's constant.
  - flock is per open file description, so the agent's lock excludes controller processes
    and also a second concurrent `/scan` request in the same agent. The second request
    waits, then gets 409.
  - Agent and controllers run as the same user, in the same service, with no PrivateTmp,
    so they share the same `/tmp` file.
  - A controller waiting on the lock while a scan holds it waits at most about 10 s,
    well under its 90 s fallback.
- Alternative, not recommended now: move `ble_connect_lock` into a tiny
  `sphero_instance_controller/ble_lock.py` that both import. That's cleaner long-term, but
  it touches a controller file that already has uncommitted edits, during a live 13-robot
  session.

## Detailed Plan

### Step 1: New module `sphero_worker_agent/ble_scan.py` (~70 lines)
- Files: `/home/svaghela/sphero_ros2/src/sphero_worker_agent/sphero_worker_agent/ble_scan.py` (new)
- Contents:
  - `DEFAULT_BLE_CONNECT_LOCK = '/tmp/sphero_ble_connect.lock'`, `LOCK_POLL_S = 0.25`,
    `LOCK_SLACK_S = 5.0`, `MIN_S, MAX_S, DEFAULT_S = 1, 10, 4`.
  - `clamp_duration(raw) -> float`: parses the value and clamps it to 1-10. A missing or
    unparsable value gives 4.
  - `@contextmanager ble_lock(timeout) -> yields bool acquired`. Same flock poll as the
    controller, returns False on timeout and never proceeds unlocked.
  - `sphero_prefixes()`: derived from spherov2, with a static fallback.
  - `discover(duration) -> list[(name, address, rssi)]`: lazy-imports bleak and calls
    `asyncio.run(BleakScanner.discover(timeout=duration, return_adv=True))`. The name is
    `adv.local_name or dev.name`.
  - `filter_and_dedupe(raw, prefixes) -> list[dict]`: keeps names with a Sphero prefix,
    keeps the max-RSSI entry per name, and sorts by RSSI descending.
  - `scan(duration, discover_fn=discover) -> (status, robots)`: does
    `with ble_lock(duration + LOCK_SLACK_S) as ok:`. If the lock wasn't acquired it returns
    busy; otherwise it runs discover, then filter_and_dedupe.

### Step 2: `GET /scan` route in `agent.py`
- Files: `/home/svaghela/sphero_ros2/src/sphero_worker_agent/sphero_worker_agent/agent.py`
- `create_app(manager, token, worker_name=None, scan_fn=ble_scan.scan)`. Both new params
  are optional, so the existing call and tests are unchanged. `worker_name` defaults to
  `socket.gethostname()`.
- The route is wrapped in `@require_token`:
  - busy -> 409 `{"worker", "busy": true, "error": "BLE connect in progress"}`
  - exception (BleakError, adapter down, etc.) -> 500 `{"worker", "error": str(exc)}`,
    and the error is logged to stdout/journal.
  - success -> 200 `{"worker", "duration_s", "robots"}`.
- Update the module docstring's route list.

### Step 3: Worker name on existing routes (optional, see contract note 1)
- 3a: `main()` passes `socket.gethostname()` into `create_app`.
- 3b: `/health` -> `{"status":"ok","worker":...}`; `/status` adds `"worker"` alongside
  `spheros`/`count`.

### Step 4: Tests, new `test/test_scan.py`
- Files: `/home/svaghela/sphero_ros2/src/sphero_worker_agent/test/test_scan.py` (new).
  Plain pytest functions with `tmp_path`/`monkeypatch`, matching `test_manager.py`. No BLE
  hardware involved.
- Lock tests use a real flock on a tmp file via `monkeypatch.setenv('SPHERO_BLE_CONNECT_LOCK', ...)`:
  - acquire, then release, then re-acquire works.
  - lock held by another fd -> `ble_lock(0.3)` yields False within about 0.5 s.
  - the lock is released when the body raises.
- `filter_and_dedupe`:
  - drops non-Sphero names and `None` names.
  - keeps the strongest RSSI per name.
  - sorts by RSSI.
  - accepts BB-/SK- prefixes.
- `clamp_duration`: covers the default, 0 -> 1, 99 -> 10, "abc" -> 4, and "2.5".
- Route tests through the Flask test client, with `create_app(MagicMock manager, 'tok',
  worker_name='rpi4-test', scan_fn=fake)`:
  - 401 without a token.
  - 200 shape, with duration clamped and passed through.
  - 409 when fake_scan returns busy.
  - 500 when fake_scan raises.
  - an end-to-end 409: real `scan` with `discover_fn` stubbed, the lock held by the test,
    and `LOCK_SLACK_S` monkeypatched small.
  - `/health` and `/status` include `worker` (if Step 3b is approved).
- Commands:
  `cd /home/svaghela/sphero_ros2/src/sphero_worker_agent && python3 -m pytest -q test`

### Step 5: Build
- `cd /home/svaghela/sphero_ros2 && colcon build --packages-select sphero_worker_agent`
- Safe during the live session. The running agents have already imported their modules,
  the new `ble_scan.py` isn't loaded until restart, and no controller package is rebuilt.

### Step 6: Docs
- Add `/scan` and the lock note to `/home/svaghela/sphero_ros2/src/sphero_worker_agent/README.md`.

### Step 7: Deploy (NOT done by me; needs user go-ahead and a session break)
- `ssh 10.0.0.1X sudo systemctl restart sphero-worker-agent` on each Pi.
- **Restarting drops every robot on that Pi.** On SIGTERM the agent's handler runs
  `manager.teardown_all()`, which SIGTERMs each Sphero process group (SIGKILL after 10 s).
  `KillMode=mixed` then SIGKILLs anything left in the service cgroup.
  `os.setpgrp` doesn't move children out of the cgroup, so nothing survives. With 4 robots
  per Pi, teardown can take up to 40 s, longer than `TimeoutStopSec=30`, so systemd
  SIGKILLs the remainder.
- The new agent also has no memory of the old trees, so the webserver has to re-add those
  robots afterwards.
- Recommendation: deploy between sessions. Otherwise do a rolling restart, one Pi at a
  time (up to 4 robots offline per step), re-adding its robots before moving on.
- First live check: on a Pi with no active links, run
  `curl -H "Authorization: Bearer $TOKEN" 'http://10.0.0.11:8181/scan?duration=4'`.
  Then repeat on a Pi with 4 live links and watch for link drops (see risks).

## Expected Outcomes
- `GET /scan` returns advertising Spheros with name, address and RSSI, de-duplicated and
  filtered, within about duration+1 s when the lock is free.
- Returns 409 instead of interfering when a controller is mid scan/connect, and never
  blocks longer than about 2*duration+5 s.
- No change in behaviour for /spawn, /status, /health (apart from the optional `worker` key).

## Potential Risks & Considerations
- **Scanning alongside live links:** the lock only serializes against scan+connect. It
  doesn't protect the up-to-4 already-connected links on that adapter from extra radio
  time during a 4 s active scan. The BlueZ/Pi4 radio is usually fine with this, but it
  hasn't been verified on this fleet.
  - Mitigation: the dashboard should scan only on user click, never on a poll.
  - Validate on one loaded Pi before relying on it.
  - If drops appear, a follow-up could pass `scanning_mode="passive"` (needs BlueZ
    experimental passive-scan support, so it's not default).
- The duplicated default lockfile path could drift from the controller's constant. It's
  mitigated by a cross-reference comment; the shared `ble_lock.py` module above is the
  proper fix later.
- `asyncio.run` from a Flask thread is fine because the request thread has no loop. A
  BlueZ "InProgress" error, if the adapter is busy outside our lock (e.g. a manual
  bluetoothctl scan), surfaces as a 500 with the message.
- bleak's `BLEDevice.rssi` deprecation is avoided by using `return_adv=True`.

## Testing Plan
- Unit/route tests (Step 4) pass locally on rpi5-main (flask, bleak and spherov2 are
  importable there, and the tests don't need them).
- After deploy: run curl on each Pi, then check that a robot shown by `/scan` can be added
  via the dashboard. Hit `/scan` while a robot is being added and confirm 409 rather than
  a connect failure.

## Approval Status
- [x] Waiting for user approval
- [x] Approved
- [x] Executed (built; Pi restart deferred)
