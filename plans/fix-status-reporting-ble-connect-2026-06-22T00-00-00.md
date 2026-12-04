# Fix Falsely-Optimistic Deploy Status (BLE connect state)

**Created:** 2026-06-22T00:00:00
**Status:** Pending Approval

## Task Description
The dashboard batch-deploys N Spheros; the portal shows ALL as "running/connected"
even when only some actually connected over BLE. Make `/api/spheros` status reflect
ACTUAL BLE connection state, distinguishing connecting / connected (running) / failed.

## Analysis (root cause, grounded in code)

Status path:
1. `POST /api/spheros/batch` -> `manager.add_spheros_batch()` -> `manager.add_sphero()`
   (multirobot_webapp.py).
2. `add_sphero` spawns `sphero_instance_websocket_server.py <name> <port>`, sleeps 2s,
   and if `process.poll() is None` marks status `running` (line ~555). The websocket
   server is just a Flask/ROS shell — it does NOT itself connect BLE.
3. The websocket server auto-starts controllers ~1s later in a thread. The DEVICE
   controller (a grandchild process) performs the real BLE scan+connect with up to
   3 attempts x 2.5s backoff (sphero_instance_device_controller_node.py main()).
4. On total connect failure the device controller publishes `device_error`; the
   websocket server's `device_error_callback` then `os._exit(1)`.

**The wrong signal:** `SpheroInstanceManager._instance_status()` (multirobot_webapp.py
~line 1092) reports status from `instance['process'].poll()` ONLY — i.e. "is the
websocket shell process alive." At the 2s check the BLE connect hasn't even been
attempted, so every unit reads `running`. Under the per-host BLE connect lock, the 6
failing units serialize through their retries (lock timeout 90s) and can stay alive —
and thus keep reading `running` — for a long time before `os._exit(1)`. Even after they
exit, the best the current code can show is `stopped`, never `connecting`/`failed`.

**The signal we already have but ignore:** the websocket server exposes
`GET /api/status` -> `get_status()` returning:
- `controller_ready`: True only after the device controller cleared its early-exit
  window (start_controllers succeeded).
- `connected`: True when sensor/state/battery/status ROS messages arrived within the
  last 10s — direct proof the BLE link is up and the device is publishing.

The fix is to poll this existing endpoint and derive a truthful status from it.

## Detailed Plan

### Step 1: Add a cached health poll of each LOCAL instance's /api/status
- File: `src/multirobot_webserver/multirobot_webserver/multirobot_webapp.py`
- Add a small cached HTTP GET helper `_instance_health_cached(instance)` on
  `SpheroInstanceManager`, mirroring the existing `_agent_status_cached` TTL pattern
  (reuse `AGENT_STATUS_TTL`, a (1,2)s timeout). Caches `{ts, data}` per instance name
  in a new `self._instance_health_cache` dict (init in `__init__`). Never raises; returns
  the parsed `/api/status` JSON or None if unreachable.
- Rationale: per-request listing must never block on a slow/dead instance — same
  constraint already honored for remote workers.

### Step 2: Make `_instance_status` derive truthful LOCAL status
- File: same. Rewrite the local branch of `_instance_status` (worker_name is None):
  - If `process.poll()` is not None -> `'failed'` (process died = BLE connect failed
    and the server self-exited, or it crashed). (Was `'stopped'`.)
  - Else poll `_instance_health_cached`:
    - data is None (server up but /api/status not answering yet) -> `'connecting'`.
    - `data['connected']` True -> `'running'` (real BLE telemetry flowing).
    - `data['controller_ready']` True but not yet `connected` -> `'connecting'`
      (controllers launched, waiting on first telemetry).
    - else -> `'connecting'` (still in the device-controller connect/retry window).
  - Remote branch unchanged.
- Net new status strings surfaced by `/api/spheros`: `connecting`, `running`, `failed`
  (plus existing remote `unreachable`/`unknown`/`stopped`).

### Step 3: Seed initial status as `connecting`, not `running`
- File: same, in `add_sphero` local path. The spawn-time block currently sets
  `instance_info['status'] = 'running'` after the 2s poll. Change the seeded value to
  `'connecting'` (the authoritative value is recomputed by `_instance_status` on every
  listing anyway; this just avoids a one-frame `running` flash before the first poll).
  Keep the process-died branch (returns failure) unchanged.

### Step 4: Frontend — render `failed`/`connecting` distinctly
- File: `src/multirobot_webserver/static/js/app.js`, `unitTile()` (~line 845) and the
  drop detector (~line 330).
- The tile already maps any non-running/non-starting state to the red "error" dot and
  shows the uppercased status label, so `FAILED` already renders red with correct text.
  Add `connecting` to the amber/"starting" dot bucket so a still-connecting unit looks
  pending, not failed: `dotState = (state === 'running') ? 'online' : ((state ===
  'starting' || state === 'connecting') ? 'starting' : 'error')`.
- In `flagUnexpectedDrops` (~line 330) treat `connecting` like `starting` so a unit
  mid-connect doesn't fire a spurious "link lost" toast.
- `runningCount()` / `irUnits()` already gate on `status === 'running'`, which now means
  truly-connected — correct, no change.

### Step 5: Build
- `colcon build --packages-select multirobot_webserver` (Python+static install).
- `sphero_instance_controller` is NOT modified (it already exposes /api/status), so no
  rebuild there.

## Expected Outcomes
- `/api/spheros` reports `connecting` while a unit's device controller is still trying
  to connect, `running` only once real BLE telemetry is flowing, and `failed` once the
  instance process has exited from a connect failure.
- In the 11-deploy scenario: the ~5 that connect read `running`; the 6 that don't read
  `connecting` during their retry window and then `failed` once they self-exit.

## Potential Risks & Considerations
- Added per-listing HTTP GETs to each local instance. Bounded by a short timeout + TTL
  cache so `/api/spheros` polling cost stays low and can't stall on a hung instance.
- `connected` uses a 10s telemetry window; a deep-connected but silent unit could read
  `connecting` for up to 10s. Acceptable — telemetry starts within ~1s of a real connect.
- Surgical: deploy pipeline, ports, tags, markers, remote-worker path all unchanged.

## Testing Plan (hardware-free / static; user live-tests)
- `python3 -m py_compile` the edited webapp; `colcon build --packages-select
  multirobot_webserver`.
- Static review of `_instance_status` branches against `get_status()` keys.
- User live-test: batch-deploy 11, watch `/api/spheros` — failed units must read
  `connecting` then `failed`, connected units `running`.

## Also Report (5/11 assessment) — see final summary, not fixed here.

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
