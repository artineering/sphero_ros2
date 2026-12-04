# BLE quiet gate v2: worker-agent connect queue over ROS

**Created:** 2026-11-16T23:25:13Z
**Status:** Implemented in staging, tests green; NOT applied to the live tree (see Execution notes)
**Supersedes the signal source of:** plans/ble-quiet-gate-during-connects-2026-11-16T00-00-00Z.md (hold/release mechanics are kept)

## Task Description

The per-Pi quiet gate works, but its "someone is still connecting" signal is wrong.
That signal is a shared flock taken at the start of the controller's `main()`, and it
appears 15-25 s after spawn, because startup over NFS on a Pi4 is that slow.
Already-connected robots saw an empty queue and released after about 3.3 s. Then they
dropped while the next robot on the same Pi scanned and connected (58EF, 2A3C, 0776,
6394, 3660, D137, BBBE).

The fix: the worker agent owns the queue. It adds a robot **at spawn time, before
`Popen`**. It publishes the queue as a latched ROS topic per host. Device controllers
gate on that topic. The controller also reports its pre-connect stage
(`initializing` / `connecting`) on `/status`, so the agent and the dashboard can see it.

## Analysis (current code, uncommitted, live on workers)

- `sphero_instance_device_controller_node.py`
  - `pending_connect_marker()` holds LOCK_SH on `/tmp/sphero_ble_pending.lock` around
    the initial connect loop in `main()`.
  - `pending_connects()` probes with LOCK_EX|LOCK_NB.
  - `_quiet_gate_enter/_tick/_release` hold until the queue reads empty for
    `BLE_QUIET_SETTLE` (3 s) or until `BLE_QUIET_MAX_HOLD` (60 s).
  - The gate is one-shot per connection.
  - `rebind_connection()` re-enters the gate for the reconnecting robot itself.
    Reconnects never take the marker, so they never hold neighbours.
  - `quiet_sensor_stream()` runs inside `ble_connect_lock()`.
- `/status` today carries `connection_state` = `connected | reconnecting | disconnected`.
  - The payload comes from `_status_payload()`.
  - It is published by `publish_connection_state()` and by the heartbeat every 5 s.
  - Before the node exists (that is, during the whole connect phase), nothing is
    published on `/status`. On failure, only `device_error` is published (from `temp_node`).
- Worker agent (`agent.py`, `manager.py`)
  - Pure Flask, no rclpy. Flask runs in a daemon thread, and the main thread parks on
    an Event for signal-safe teardown.
  - `manager.spawn()` does `Popen` under `self._lock`, then sleeps 2 s and checks liveness.
  - `manager` tracks only the root process, which is the websocket server.
  - The websocket server watches the device controller for only about 2 s
    (`start_controllers`). So a controller that dies later is **not** reflected in the
    agent's process state. The agent therefore needs ROS-level signals or a timeout,
    not just `poll()`.
  - Spawned children inherit the agent env (`_build_env`). The websocket server's
    `Popen` of the controller passes no `env=`, so it inherits too.
    So **env injected by the agent reaches the device controller.**
- Webserver `FleetNode._on_status`: any state not in `LINK_DOWN_STATES` takes the
  `else` branch and sets `last_seen = now`.
  **A robot that publishes `initializing`/`connecting` would read `running` on the
  dashboard.** This needs a web-side change (section W), shipped with this change or
  suppressed by an env flag (see Rollback).
- `overhead_tracker_node._on_robot_status`: on `connected` after any other non-None
  state, it resets the heading offset (a no-op with no offset) and re-applies tracking
  LEDs only if the robot is already linked. `initializing` before `connected` is benign.
- DDS: Cyclone static peers with multicast off, `MaxAutoParticipantIndex=30`.
  - Every process is a participant.
  - Today a Pi has 4 robots × 4 processes = 16 participants. The agent adds 1, giving 17. Fine.
  - Cross-host discovery is about 2.6 s. A new reader on an already-discovered
    participant matches in well under 1 s.
- Install is built on rpi5 and NFS-shared, so we build once on rpi5. The Pis need no build.
- Hostnames are `rpi4-node01..04`. A `-` is illegal in a ROS name token, so the topic
  token must be sanitized (`rpi4_node01`).

## Design decisions

### D1. Message type: `std_msgs/String` carrying JSON (chosen)
- It matches `/status`, `/device_error` and `/task/status`.
- It is readable with `ros2 topic echo` and needs no rosidl change.
- `sphero_instance_controller` *does* generate msgs (ament_cmake + rosidl), so a typed
  `ConnectQueue.msg` is possible. But it would force typesupport for the agent and widen
  the blast radius for a 4-field payload. Not justified.

Topic: `/worker/<host_token>/connect_queue`. QoS is `reliable`, `transient_local`,
`keep_last(1)`. The publisher and the subscriber must both be transient_local.

```json
{
  "host": "rpi4-node01",
  "seq": 17,
  "pending": [
    {"name": "SB-1E2D", "spawn_id": "6f1c…", "since": 1763335120.4, "stage": "spawned"},
    {"name": "SB-D519", "spawn_id": "a02b…", "since": 1763335128.9, "stage": "connecting"}
  ]
}
```
- `stage` is one of `spawned` (no beacon yet), `initializing` or `connecting`.
  It is the latest stage the agent has seen on the robot's `/status`.
  It is used only for logs and debugging; the gate looks only at `name`.
- The queue is republished **on every change**, plus a 5 s refresh.
  The refresh lets controllers detect a dead agent (D6).

### D2. Host name agreement
- New shared helper module `sphero_instance_controller/ble_connect_queue.py`.
  It is pure Python plus a QoS builder, and the agent already `exec_depend`s on this package.
  - `resolve_host()` returns `os.environ['SPHERO_WORKER_HOST']` if set, otherwise `socket.gethostname()`.
  - `host_token(host)` replaces `[^A-Za-z0-9_]` with `_`, and prefixes `h_` if the result starts with a digit.
  - `connect_queue_topic(host)` returns `/worker/<token>/connect_queue`.
  - `CONNECT_QUEUE_QOS` is the QoS above.
  - `parse_queue(data)` returns a dict, or None if the data is malformed.
  - `others_pending(queue, self_name)` returns a list of names.
- The agent injects `SPHERO_WORKER_HOST=<its resolved host>` into every spawn env.
  Both sides use the same helper, so the topic matches even if the controller's own
  `gethostname()` differed.
  - A manual `ros2 run` on a worker falls back to `gethostname()`, which is the same machine.

### D3. Spawn identity (same robot respawned)
- The agent generates `spawn_id = uuid4().hex` per spawn and injects it as `SPHERO_SPAWN_ID`.
- The controller adds `spawn_id` to every `/status` payload.
- The agent only acts on a `/status` or `/device_error` whose `spawn_id` matches the
  queue entry. A payload with no `spawn_id` comes from legacy code; the agent accepts it by name.
- Result: the old process's `disconnected` burst during teardown, or its late
  heartbeats, can never remove the new entry.

### D4. Queue entry lifecycle (agent)
| Event | Action |
|---|---|
| `spawn()`, under the manager lock, **before `Popen`** | add `{name, spawn_id, since=now, stage='spawned'}`, publish |
| `Popen` raises | remove, publish |
| 2 s startup check finds the process dead (`_reap` in spawn) | remove, publish |
| `/sphero/<ns>/status` with state `connected` or `disconnected` (matching spawn_id) | remove, publish |
| `/sphero/<ns>/status` with `initializing`/`connecting` | update `stage`, `last_beacon=now` (publish only if the stage changed) |
| `/sphero/<ns>/device_error`, any error (matching spawn_id or legacy) | remove, publish. This covers `toy_not_found`/`connect_failed` after 3 attempts |
| `teardown(name)` / `teardown_all()` | remove, publish |
| 1 s housekeeping timer: root process exited (`manager.is_alive(name)` False) | remove, publish |
| Beacon seen, then silent for `WORKER_CONNECT_BEACON_STALE` (10 s) | remove (controller crashed mid-connect), publish |
| No beacon within `WORKER_CONNECT_FIRST_BEACON` (60 s) of spawn | remove (controller died during import, before rclpy), publish. The observed spawn-to-`main()` time is 15-25 s |
| Hard cap `WORKER_CONNECT_ENTRY_TIMEOUT` (150 s) since spawn | remove, publish. This is the backstop for a controller hung inside a connect that still beacons |

A reconnect never adds to the queue, because only `spawn()` adds. So **reconnects
never hold neighbours**, the same as today.

### D5. Controller stage reporting
- `initializing`: published from `main()` right after `temp_node` exists, by a small
  `PreConnectBeacon`.
  - It is a daemon thread that publishes on `temp_node` every 1 s, the same pattern as
    the existing reconnect beacon.
  - Repeating matters: the first publish happens before DDS discovery has matched any
    subscriber, and `/status` is volatile.
- `connecting`: set as the first statement inside `with ble_connect_lock(...)`, which
  means the lock has been acquired and the scan is about to run.
  - It stays `connecting` through the retries.
- The beacon is stopped before `temp_node.destroy_node()`, on both the success and the
  failure paths.
- `connected`: published by the node as today, at hold entry and again at release.
- New `/status` payload fields:
  - `holding` (bool, `self._quiet_hold`).
  - `spawn_id` (string or null).
  - The pre-connect payload is `{sphero_name, timestamp, connection_state, spawn_id, holding: false}`
    with no battery field. The webserver ignores battery on `/status`, and the instance
    web UI's `app.js` guards `state.battery &&`.
- `connection_state` keeps its existing three values plus the two pre-connect ones.
  `holding` is a **field, not a state**, so `connected`/LINK_DOWN logic is unchanged.

### D6. Controller gate on the queue
- In `__init__`, before `_quiet_gate_enter()`, subscribe to `connect_queue_topic(resolve_host())`
  with `CONNECT_QUEUE_QOS`.
  - The callback stores `self._queue = parse_queue(msg.data)` and `self._queue_rx = time.monotonic()`.
  - Malformed data is ignored and does not count as heard.
- New `_pending_connects_now()` replaces the bare `pending_connects()` call in
  `_quiet_gate_enter/_tick`. It returns `(pending: bool, source: str)`, depending on
  `BLE_GATE_SOURCE`:
  - `queue_fresh = self._queue_rx is not None and now - self._queue_rx <= BLE_QUEUE_STALE (15 s)`.
  - If `queue_fresh` is true, return `(bool(others_pending(self._queue, self.sphero_name)), 'queue')`.
    The robot's own entry is always excluded: right after connect, the agent has not yet
    seen our `connected`.
  - If no queue has ever been heard and `now - self._hold_t0 < BLE_QUEUE_WAIT (5 s)`,
    return `(True, 'awaiting_queue')`. The robot stays quiet while DDS matches the new reader.
  - Otherwise use the flock fallback, `(pending_connects(), 'flock')`. This covers a manual
    `ros2 run`, Pi5-local spawns by the webserver, a not-yet-upgraded agent,
    `WORKER_CONNECT_QUEUE=0`, and a dead agent (stale queue).
  - `BLE_GATE_SOURCE=flock` gives today's behaviour exactly.
  - `BLE_GATE_SOURCE=queue` turns the flock off. With no fresh queue, the queue counts as empty once `BLE_QUEUE_WAIT` has passed.
- Logs:
  - Entry and release lines gain `source=` and, for the queue source, the list of names
    being waited on.
  - E.g. `[ble-gate] SB-D519 quiet: waiting on [SB-1E2D, SB-7DA2] (source=queue); holding up to 120.0 s`.
  - A change in the waited-on set is logged once per change, not per tick.
- **Max hold: 120 s** (`SPHERO_BLE_QUIET_MAX_HOLD` default 60 → 120). Budget, 4 per Pi with spawns 8 s apart:
  - The last robot is spawned at about +24 s and reaches `main()` at about +45 s.
  - It then waits behind about 3 serialized scan+connects (5-10 s each). One retry can add about 12 s.
  - The first robot connects at about +25-30 s and so typically holds 35-55 s.
    That is above the old 60 s cap in the bad case, so the D519/7DA2/1E2D timeouts would
    recur at 60 s.
  - 120 s covers a failed straggler (3 attempts) with margin.
  - It is still far below the agent's 150 s entry cap, and it does not interact with
    `INSTANCE_CONNECT_WINDOW` (180 s), because the robot already reports `connected`.
- **Settle: keep the mechanism, lower the default 3.0 → 1.0 s.**
  - With the queue populated at spawn, the spawn race that justified 3 s is gone.
  - The remaining job is to absorb DDS ordering jitter, e.g. a neighbour's removal being
    seen just before a respawn's add. That needs about 1 s.
  - Settle cannot paper over a later spawn anyway. A robot spawned after everyone released
    is handled by the one-shot rule, the same as today.
- One-shot per connection, and `rebind_connection()` re-entering the gate for the
  reconnecting robot itself: **both unchanged.**
- `ble_connect_lock()` and `quiet_sensor_stream()` inside it: **unchanged.**

### D7. Flock pending marker: keep it as the fallback (recommended)
- It costs nothing at runtime (one LOCK_SH).
- It is still correct for robots that are already inside `main()`.
- It is the only signal for the non-agent paths: Pi5-local spawns, manual `ros2 run`,
  and a mixed-version deploy.
- When a fresh queue exists, the queue is authoritative and the flock is not consulted.
  Consulting both would be harmless (flock ⊆ queue for agent spawns) but adds a second
  source to reason about.
- Removal can happen later, in a separate change, once the queue has run on the fleet
  for a while. Removing it now would make every non-agent launch run ungated after 5 s.

### D8. Agent becomes a ROS node
- New module `sphero_worker_agent/connect_queue.py`:
  - `ConnectQueue` (no rclpy): `add`, `remove`, `on_status(name, payload, now)`,
    `on_device_error(name, payload)`, `housekeep(now, is_alive)` and `snapshot()`.
    - All methods run under a `threading.Lock`.
    - Each mutator returns `True` if the published content changed.
    - An injected `publish(dict)` callback is called on change.
    - This class is the unit-test surface.
  - `ConnectQueueNode(Node)`, node name `sphero_worker_agent_<host_token>`:
    - Owns the transient_local publisher and a 1 s timer.
    - The timer runs `housekeep` and the 5 s refresh, and applies **pending subscription
      changes** (create or destroy `/sphero/<ns>/status` and `/device_error` subs per
      name), so every entity change happens on the executor thread.
    - `track(name, spawn_id)` and `untrack(name)` are called from Flask threads.
      They mutate `ConnectQueue`, which publishes immediately (rclpy publish is
      thread-safe), and they enqueue the sub change.
    - The subs use the same QoS as the webserver's `/status` subs (reliable, volatile, depth 10).
- `manager.py`: optional `hooks` object, passed as `SpheroProcessManager(..., queue_hooks=None)`.
  - `spawn()` calls `hooks.on_spawn(name, spawn_id)` before `Popen`.
  - The spawn env adds `SPHERO_WORKER_HOST` and `SPHERO_SPAWN_ID` via `_build_env(extra)`.
  - `hooks.on_gone(name)` is called on a Popen failure, in `_reap`, and in teardown.
  - A new public `is_alive(name)` takes the lock and wraps `_is_alive`.
  - With no hooks, behaviour is identical to today (existing tests stay valid).
- `agent.py` `main()`:
  - If `WORKER_CONNECT_QUEUE` is not `0`, call
    `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)`, so the agent's own
    SIGTERM/SIGINT teardown keeps working.
  - Build the node and spin a `SingleThreadedExecutor` in a daemon thread.
    Pass `queue_hooks=node` to the manager.
  - Publish an initial empty queue at startup. That makes the agent's restart explicit.
  - On shutdown: `teardown_all()` (which empties the queue and publishes), then
    `executor.shutdown()`, `node.destroy_node()`, `rclpy.try_shutdown()`.
  - If rclpy import or init fails, log it and run Flask-only. The agent must never fail
    to serve because of DDS.
- `package.xml` (agent): add `<exec_depend>std_msgs</exec_depend>`. `rclpy` is already there.

## Edge cases

| Case | Behaviour |
|---|---|
| **Agent restart while robots connect** (systemd stop/restart) | `KillMode=mixed` plus the agent's teardown kills every tree on that Pi, as today. The new agent publishes `pending: []`. Nothing is left to gate. Deploy with the fleet down (below). |
| **Agent dies uncleanly** (no teardown, children orphaned) | Its publisher disappears, so the 5 s refreshes stop. Controllers treat the queue as stale after 15 s and fall back to the flock, which is correct for robots still in `main()`. A restarted agent publishes empty, which is authoritative but does not know the orphans. That is a pre-existing manager limitation; orphans are noted in the log. |
| **Controller crashes before connect, after rclpy init** | The beacon stops. The agent removes the entry after 10 s of silence. If the root websocket server exits, it is removed sooner. |
| **Controller dies during import** (no beacon ever) | Removed at the 60 s first-beacon deadline, or when the root exits. Neighbours hold at most until then, and never past 120 s. |
| **Robot never connects** (SB-9999, powered off) | After 3 attempts the controller publishes `device_error` (`toy_not_found`/`connect_failed`), and the agent removes the entry at once. Backstops: the beacon-stale rule and the 150 s cap. |
| **Robot connects but its `connected` /status is lost** | The status pub is reliable, and the heartbeat repeats `connected` every 5 s, so removal is delayed by at most about 5 s. |
| **Same robot respawned** | Teardown removes the old entry. Spawn adds a new one with a new `spawn_id`. The old process's late `disconnected`/heartbeats don't match and are ignored. |
| **Teardown of a robot that is still pending** | It is removed immediately, so its neighbours release after the 1 s settle. |
| **Late-joining controller** | transient_local depth 1 delivers the latest queue on match. Until then the robot is `awaiting_queue` and quiet for up to 5 s, then falls back to the flock. |
| **Drop during hold** | Unchanged: the disconnect listener sets `ble_link_down`, the tick pauses, and rebind re-enters the gate. |
| **Robot spawned after everyone released** | The one-shot rule means released robots don't re-hold, as today. The new robot's own scan may still contend. Out of scope. |
| **Two robots releasing at once** | All held robots on a Pi release within one settle, then send stream + LEDs + battery together. This is pre-existing. A 0-2 s release jitter is a possible follow-up; it is not in this plan. |
| **Tracker LEDs vs. release** (pre-existing) | On a reconnect, the tracker re-applies tracking LEDs at `connected` (hold entry). `_apply_initial_leds` at release then overwrites them. Not changed here. The web or tracker side could wait for `holding=false`. Noted only. |

## Detailed Plan

### Step 1: Shared helper module
- Files: **new** `src/sphero_instance_controller/sphero_instance_controller/ble_connect_queue.py`.
  It is installed by the existing `*.py` DIRECTORY rule in CMakeLists, so no CMake edit is needed.
- Contents per D2: `resolve_host`, `host_token`, `connect_queue_topic`, `CONNECT_QUEUE_QOS`,
  `parse_queue`, `others_pending`, plus the constants
  `ENV_WORKER_HOST='SPHERO_WORKER_HOST'`, `ENV_SPAWN_ID='SPHERO_SPAWN_ID'` and
  `PRE_CONNECT_STATES=('initializing','connecting')`.

### Step 2: Device controller
- File: `sphero_instance_device_controller_node.py`.
- Constants:
  - `BLE_QUIET_MAX_HOLD` default → 120.0.
  - `BLE_QUIET_SETTLE` default → 1.0.
  - New `BLE_GATE_SOURCE = env 'SPHERO_BLE_GATE_SOURCE'` (`auto|queue|flock`, default `auto`).
  - New `BLE_QUEUE_WAIT = 5.0`, `BLE_QUEUE_STALE = 15.0` (env-overridable through `_env_float`, same pattern).
  - New `BLE_PRECONNECT_STATUS = env 'SPHERO_BLE_PRECONNECT_STATUS'` (default 1).
  - Update the gate comment block.
- `PreConnectBeacon` class (module level, next to `pending_connect_marker`):
  - `__init__(publisher, sphero_name, spawn_id, period=1.0)`, plus `set_stage(stage)` and `stop()`.
  - It is a daemon thread that publishes JSON on each tick and immediately on `set_stage`.
  - It does nothing if `BLE_PRECONNECT_STATUS` is off.
- `main()`:
  - After `temp_node` and `sphero_name`: create a `status` publisher on `temp_node` (`f'{topic_prefix}/status'`, depth 10). Start the beacon with `initializing`.
  - First line inside `with ble_connect_lock(...)`: `beacon.set_stage('connecting')`.
  - `beacon.stop()` before either `temp_node.destroy_node()` (success and failure) and in the outer `finally`.
  - `pending_connect_marker` is unchanged (D7).
- Node:
  - `__init__`: `self.spawn_id = os.environ.get(ENV_SPAWN_ID)`.
  - Create the queue subscription and the `_queue`/`_queue_rx` state **before** `_quiet_gate_enter()`.
    The subscription is skipped when `BLE_GATE_SOURCE == 'flock'`.
  - `_on_connect_queue(msg)`.
  - `_pending_connects_now()` per D6. `_quiet_gate_enter/_tick` call it and keep the
    waited-on names and source for logging.
  - Release logs include `source`.
  - `_status_payload()`: add `holding` and `spawn_id`.
- Untouched: `ble_connect_lock`, `quiet_sensor_stream`, `_reconnect`, the one-shot logic,
  the probe and sensor and heartbeat guards.

### Step 3: Worker agent
- **New** `src/sphero_worker_agent/sphero_worker_agent/connect_queue.py` (D8).
- `manager.py`:
  - `queue_hooks` param.
  - `spawn_id` generation.
  - `_build_env(extra=None)`.
  - Hook calls in `spawn` (before `Popen`, on Popen failure, on the startup-dead path),
    `teardown` and `_reap`.
  - Public `is_alive`.
- `agent.py`:
  - rclpy init with signal handling off.
  - Executor thread.
  - Wire the hooks.
  - Graceful Flask-only fallback.
  - Update the docstring env list: `WORKER_CONNECT_QUEUE`, `WORKER_CONNECT_ENTRY_TIMEOUT`,
    `WORKER_CONNECT_FIRST_BEACON`, `WORKER_CONNECT_BEACON_STALE`.
- `package.xml`: `std_msgs` exec_depend.
- `systemd/sphero-worker-agent.service`:
  - Update the commented `SPHERO_BLE_QUIET_*` defaults (60 → 120, 3 → 1).
  - Add commented `SPHERO_BLE_GATE_SOURCE=auto`, `SPHERO_BLE_PRECONNECT_STATUS=1` and `WORKER_CONNECT_QUEUE=1`.

### Step 4: Tests (fakes, existing patterns)
- `src/sphero_worker_agent/test/test_connect_queue.py` (new). These are pure `ConnectQueue` tests with a fake publish list and a fake clock.
  1. `add` publishes `pending=[name]` with stage `spawned`, and `seq` increments.
  2. `connected` / `disconnected` with a matching spawn_id remove the entry. A mismatched spawn_id is ignored. A missing spawn_id (legacy) removes the entry.
  3. `initializing`→`connecting` updates the stage and publishes once per change, not per beacon.
  4. Any `device_error` removes the entry.
  5. `housekeep`: a dead root is removed. A beacon silent for 10 s is removed. No beacon by 60 s is removed. The 150 s cap applies. A live and fresh entry is kept.
  6. Respawn: add(A, id1), remove(A), add(A, id2). A late `disconnected` with id1 does not remove the entry.
  7. The 5 s refresh republishes unchanged content (a separate method `refresh_due(now)`).
- `test_manager.py` additions, using the existing fake-tree launch cmd plus a recording hooks object:
  8. `on_spawn` is called **before** the child exists. The hook records `pidfile.exists()` as False; the fake child writes it.
  9. The child env contains `SPHERO_WORKER_HOST` and `SPHERO_SPAWN_ID` matching the hook's spawn_id. The fake child dumps env to a file.
  10. `on_gone` is called on teardown, on the startup-dead path (fake cmd `exit 1`), and on a Popen failure (bad argv).
  11. No hooks: the existing tests are unchanged and pass.
- `test_agent_ros.py` (new, `pytest.importorskip('rclpy')`): one in-process test.
  - Init rclpy, build `ConnectQueueNode` with fake hooks, spin in a thread, and subscribe with transient_local **after** a track.
  - Asserts late-joiner delivery and the QoS match. Skipped where rclpy is missing.
- `src/sphero_instance_controller/test/test_ble_quiet_gate.py` additions. They reuse the
  `object.__new__` node fixture and fake clock, and feed `String(json)` into `_on_connect_queue`.
  12. Queue lists another robot: hold, `source=queue`. The flock is not consulted (monkeypatch `pending_connects` to raise).
  13. Queue lists only self: release after the 1 s settle.
  14. The queue empties, then the robot releases after the settle. Another robot re-added during the settle resets it.
  15. No queue ever: quiet (`awaiting_queue`) for 5 s, then the flock decides. A flock holder keeps the hold; no holder releases after the settle.
  16. A stale queue (no message for 15 s) falls back to the flock.
  17. `SPHERO_BLE_GATE_SOURCE=flock`: the queue is ignored and today's behaviour applies. `=queue`: no flock after the wait.
  18. Malformed JSON is ignored and does not count as heard.
  19. The 120 s default cap releases with `timeout`.
  20. `_status_payload()` has `holding` (True during the hold, False after) and `spawn_id` from env.
  21. `PreConnectBeacon` with a fake publisher publishes `initializing`, then `connecting` after `set_stage`, stops on `stop()`, and does nothing when `BLE_PRECONNECT_STATUS=0`.
  - The existing flock tests stay, since the flock is the fallback.
  - The `gated` fixture sets `BLE_GATE_SOURCE='flock'` so the existing hold/release tests keep their meaning. The new tests set `auto`.
- `src/sphero_instance_controller/test/test_ble_connect_queue.py` (new):
  - `host_token('rpi4-node01') == 'rpi4_node01'`, the digit prefix, and the env override in `resolve_host`.
  - `parse_queue` on bad input.
  - `others_pending` excludes self.

### Step 5: Build and unit tests (no restarts)
```
cd /home/svaghela/sphero_ros2
colcon build --packages-select sphero_instance_controller sphero_worker_agent
source install/setup.bash
python3 -m pytest src/sphero_instance_controller/test/test_ble_liveness.py \
  src/sphero_instance_controller/test/test_ble_quiet_gate.py \
  src/sphero_instance_controller/test/test_ble_connect_queue.py -q
python3 -m pytest src/sphero_worker_agent/test -q
colcon test --packages-select sphero_instance_controller sphero_worker_agent && colcon test-result --verbose
```
(Add `multirobot_webserver` to the build and test once section W lands.)
Report the results and leave everything uncommitted (feedback_test_before_commit).

### Step 6: Docs
- `doc/package.md`: one row for `/worker/<host>/connect_queue` and the new `/status` fields and states, in the existing topic section.
- `src/sphero_worker_agent/README.md`: a short "connect queue" paragraph with the env knobs.

## Section W: webserver changes (for the web agent; deliver together with this change)

File: `src/multirobot_webserver/multirobot_webserver/multirobot_webapp.py`
1. Add `PRE_CONNECT_STATES = ('initializing', 'connecting')`.
   In `FleetNode._on_status`, for those states:
   - set `link_state` and `link_state_at = now`;
   - **do not** touch `last_seen`;
   - log the transition once at info (first sight per spawn).
   - `connected` after a pre-connect state goes through the existing path. Its "link connected"
     log already fires for prev != connected, and `down_for` is None.
2. Store `entry['holding'] = bool(payload.get('holding', False))` on any `/status`.
   Expose it wherever the robot entry or snapshot is serialised for the UI (next to `link_state`).
3. `_instance_status()`: if `link_state in PRE_CONNECT_STATES` and `now - link_state_at <= HEARTBEAT_FRESH_SEC`
   (the beacon is 1 Hz), return `'connecting'`. This works **even past `INSTANCE_CONNECT_WINDOW`**,
   because a live beacon proves the process is alive and waiting for the BLE lock.
   - Optionally expose the finer stage (`initializing`/`connecting`) as a separate field
     rather than a new status string, so the existing CSS/JS status classes keep working.
4. UI (`static/js/app.js`, `templates/index.html`, `static/css/style.css`):
   - show the stage sub-label ("initializing" / "connecting");
   - show a "BLE quiet (holding)" badge when `holding` is true.
   - These files already have uncommitted edits, so the web agent must merge with them.
5. Tests in `test/test_fleet_node_status.py`:
   - `initializing`/`connecting` do not refresh `last_seen` and set `link_state`;
   - pre-connect followed by `connected` logs once;
   - `holding` is stored;
   - `_instance_status` gives `connecting` for a fresh pre-connect beacon past the window, and `failed` once the beacon is stale and the window is over.
- Until W is deployed, run the workers with `SPHERO_BLE_PRECONNECT_STATUS=0`. Otherwise the old webserver shows a still-connecting robot as `running`.
- The overhead tracker needs no change (see Analysis).

## Rollback (env, no code revert)
Controllers inherit the agent env, so these go in the worker unit as `Environment=` lines
and take effect on the next agent restart (fleet down).
- `SPHERO_BLE_GATE_SOURCE=flock` + `SPHERO_BLE_QUIET_MAX_HOLD=60` + `SPHERO_BLE_QUIET_SETTLE=3`: today's gate exactly.
- `SPHERO_BLE_QUIET_GATE=0`: no gate at all (pre-gate behaviour).
- `SPHERO_BLE_PRECONNECT_STATUS=0`: no `initializing`/`connecting` on `/status`. This is safe with the old webserver.
- `WORKER_CONNECT_QUEUE=0`: the agent stays Flask-only with no participant. Controllers fall back to the flock after 5 s.
- Full revert: `git checkout` of the touched files, then rebuild on rpi5 (NFS install).

## Deploy steps (only after approval and bench sign-off; fleet must be down)
1. Bring the fleet down from the dashboard (remove all robots). Check each Pi: `curl -H "Authorization: Bearer $TOKEN" http://10.0.0.1{1..4}:8181/status` shows `count: 0`.
2. On rpi5, build (Step 5) plus `multirobot_webserver` if W is ready. The Pis see the new install over NFS.
3. If W is not ready: add `Environment=SPHERO_BLE_PRECONNECT_STATUS=0` to `/etc/systemd/system/sphero-worker-agent.service` on all 4 Pis, then `sudo systemctl daemon-reload`.
4. Restart all four agents together, for example with `for h in 11 12 13 14; do ssh svaghela@10.0.0.$h sudo systemctl restart sphero-worker-agent; done`. Then check `journalctl -u sphero-worker-agent -n 20` for the "connect queue on /worker/rpi4_nodeNN/connect_queue" line.
5. From rpi5, check the latched queues: `ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /worker/rpi4_node01/connect_queue` should show `pending: []`, and the same for 02-04.
6. Restart the webserver on rpi5 (with W) the usual way.
7. Bench on 1 Pi with 4 robots:
   - `[ble-gate] ... source=queue waiting on [...]` appears at hold entry.
   - Releases show `reason=queue_empty` shortly after the last `connected`.
   - The queue echo shows entries appear at spawn and disappear at `connected`.
   - No drops during neighbours' connects.
   - Then `SB-9999`: removed at its `device_error`.
   - Then `kill -9` a controller mid-connect: removed in about 10 s.
8. Full fleet, 16 robots across 4 Pis. Compare the drop list with today's (58EF, 2A3C, 0776, 6394, 3660, D137, BBBE). Count `timeout` releases; the target is 0.
9. The user live-tests before any commit.

## Expected Outcomes
- Neighbours start holding from the moment the agent spawns a robot, about 20 s earlier than now. They release about 1 s after the last robot on that Pi connects.
- No release-then-drop during batch adds, and no 60 s cap hits in the normal case.
- The dashboard shows `connecting` (with the initializing/connecting stage) instead of a false `running`. It also shows a holding badge.
- Every mechanism has a bound: 5 s queue wait, 120 s max hold, and the 10/60/150 s agent entry limits.

## Potential Risks & Considerations
- **rclpy inside the Flask agent:** signal handling (`SignalHandlerOptions.NO`), creating entities only on the executor thread, and publishing from Flask threads (supported). If DDS is misconfigured, the agent must still serve HTTP; there is an explicit fallback for that.
- Participant count per Pi becomes 17 of `MaxAutoParticipantIndex=30`. That is fine at 4 robots per Pi, but it eats headroom for ad-hoc `ros2` CLI calls on a worker.
- A held robot is silent for up to 120 s. Firmware sleep is covered by the will-sleep ping, which was bench-checked at 60 s only. Re-check at 120 s.
- The old webserver plus new controllers mis-show `running` unless `SPHERO_BLE_PRECONNECT_STATUS=0`. The deploy order is in the steps above.
- The `/status` payload gains fields; consumers that `json.loads(...).get(...)` are unaffected. The instance web UI shows the raw `connection_state`, so `initializing` displays as text. That is fine.
- `ble_scan.py` (manual `/scan`) still does not enter the queue. That is unchanged from the previous plan.
- Hostname sanitisation must stay identical on both sides. That is why there is one helper and the agent injects `SPHERO_WORKER_HOST`.

## Approval Status
- [x] Waiting for user approval
- [x] Approved (2026-11-16, controller + worker-agent parts; web part delegated separately)
- [x] Executed in staging; patch ready, not applied

## Execution notes (2026-11-16)
- **Deviation: staged, not edited in place.** `install/sphero_instance_controller/lib/sphero_instance_controller/sphero_instance_device_controller_node.py`
  is a symlink to the src file, and the install is NFS-shared with the workers. Editing src in place would
  change every robot spawned during the user's live batched runs (new defaults: 120 s hold, pre-connect
  /status that the current webserver shows as 'running', and an import of a module that doesn't exist
  in install until a rebuild). So the work was done and built in a scratch copy of the two packages.
  The result is `plans/ble-quiet-gate-worker-connect-queue-2026-11-16T23-25-13Z.patch`, and
  `git apply --check` passes against the live tree.
- Added beyond the plan, at the coordinator's request: epoch timestamps (`t=<epoch>`) on every agent
  `[connect-queue]` add/remove/stage line, on controller stage transitions, on connect success/failure,
  and on the pending-marker lines. The `queue` payload also gains `stamp` (epoch). `device_error` from a
  failed initial connect carries `spawn_id`. `on_gone` also carries `spawn_id`, so a stale reap can't
  remove a respawn.
- Tests: controller gate/liveness/helper 77 passed; worker agent 43 passed (including the in-process
  rclpy test, run on ROS_DOMAIN_ID=77 localhost-only). Full controller suite: 3 failures that also
  fail on the untouched live tree (test_proximity_step, test_task_executor x2).


## Addendum: fleet hold (2026-11-16, coordinator/user design change, staged in the same patch)
- **Spawn flag:** `POST /spawn {"fleet_hold": true}` (only JSON `true` counts). The agent always injects `SPHERO_BLE_FLEET_HOLD=1` or `0`, so an inherited value can't leak in. `/status` (HTTP) per robot gains `fleet_hold`.
- **Release topic:** `/fleet/ble_release`, std_msgs/String JSON, reliable, transient_local, depth 1. Payload: `{seq, stamp, spawn_ids, reason}`. Helpers: `parse_release` and `release_matches` in `ble_connect_queue.py`.
- **Controller with fleet hold:**
  - After the initial connect it always holds, ignoring the per-host queue and the 120 s cap.
  - `/status` shows `connected` with `holding: true`, and the heartbeat continues.
  - It is released when `spawn_ids` contains its `SPHERO_SPAWN_ID`.
  - It is also released by `["*"]` with `stamp >= connected_at - SPHERO_BLE_FLEET_RELEASE_SKEW` (2 s). An older `*` is ignored with a warning that gives its age. The hosts are NTP-synced (offsets in ms), so 2 s only covers a release-all issued just before a robot finished connecting.
  - Cap: `SPHERO_BLE_FLEET_HOLD_MAX` (900 s), measured from the first hold entry and kept across reconnects. On the cap it logs a warning and releases itself.
  - On release it hands over to the per-host gate. That gate releases at once if nobody on the Pi is connecting, otherwise it waits as usual.
  - A reconnect during the fleet hold stays in the fleet hold. A reconnect after release uses the per-host rule.
  - The release is logged with `t=<epoch>`, reason, seq, match and time held.
- **Sleep keepalive:**
  - spherov2 0.13.0 enables power notifications at connect and answers the firmware's will-sleep notification with `ToyUtil.ping`. That is the Sphero Edu mechanism.
  - It has only been bench-checked for 60 s, and the firmware's inactivity timeout is undocumented.
  - So every hold (fleet or per-host) also does a `check_link()` battery-voltage read every `SPHERO_BLE_HOLD_KEEPALIVE` s (default 30; 0 disables). That is about 1 round trip per 30 s per robot.
- **Tests:** controller 91 passed, worker agent 46 passed (plus the same 3 pre-existing unrelated failures in the full controller suite).

## Addendum 2: sensor stream off + startup_complete (2026-11-17, user-approved after the 16-robot live run)
- Incremental patch on top of the deployed tree: `plans/ble-no-stream-startup-complete-2026-11-17.patch`. Staged in a scratch copy of the live tree; `git apply --check` passes.
- `sensor_stream` default is now `['none']` (`SPHERO_SENSOR_STREAM`). With it, `quiet_sensor_stream` stops the stream inside the connect lock whether or not the gate is on, and `_apply_sensor_stream` never re-enables it. Rollback: `SPHERO_SENSOR_STREAM=attitude`.
- Liveness without a stream:
  - The spherov2 disconnect listener is primary. It fired in 0.26 s in the 0.13.0 qualification and needs no app traffic, because link supervision runs at the link layer.
  - The `check_link` probe is a backstop and runs every `SPHERO_BLE_LIVENESS_PERIOD_NO_STREAM` = 15 s instead of 1 s.
  - The heartbeat battery read can't serve as the probe, because `update_battery_from_device` swallows errors.
  - BLE load per idle robot: 0.4 + 0.07 round trips/s, plus no notifications. Before: 0.4 round trips/s plus 2 notifications/s.
- `/sensors` is still published at 10 Hz:
  - orientation, accel, gyro and velocity are 0, because they are no longer read from SpheroEduAPI's frozen cache;
  - battery comes from the 5 s heartbeat read;
  - x/y carry the external localization position;
  - `/state` carries commanded heading, speed and LED as before.
- `/status` gains `startup_complete`.
  - At release, `connected` with `holding:false, startup_complete:false` is published before `_start_transmitting`, and `startup_complete:true` once it ends, whether it succeeded or failed.
  - It is false again on link down, and during a reconnect hold, until that reconnect's own release finishes.
- The hold keepalive is unchanged and runs only while holding (tested). The arrow and LED drawing are unchanged.
