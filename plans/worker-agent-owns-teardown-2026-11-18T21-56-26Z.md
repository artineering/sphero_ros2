# Worker agent owns Sphero tree teardown (no orphaned controllers)

**Created:** 2026-11-18T21:56:26Z
**Status:** Executed (not committed, not deployed)

## Task Description
After a deploy attempt on 2026-11-18, 7 orphaned controller processes (recorder +
statemachine for 4 robots, each `ros2 run` wrapper with ppid=1 in its own pgid) kept
running on the Pi4 workers (~28% CPU per robot, load 15). The user asked that the worker
agent, not the websocket server, own and guarantee teardown of every process of a robot.

Constraints: no commit (user live-tests first), no restart of running agents/webserver,
no fleet contact, leave other uncommitted work (recorder, deploy_job timing,
kinect_field_tracking) alone.

## Analysis

### Root cause (confirmed by reading code)
- `SpheroProcessManager.spawn()` (src/sphero_worker_agent/sphero_worker_agent/manager.py)
  starts `ros2 run ... sphero_instance_websocket_server.py` with `preexec_fn=os.setpgrp`
  and `SPHERO_SPAWN_ID=<uuid>` in its env.
- The websocket server's `start_controllers()` starts device, task, statemachine and
  recorder controllers, each with `preexec_fn=os.setpgrp`, so each gets its OWN pgid,
  outside the agent's reach.
- `manager.teardown()` does `killpg(server_pgid, SIGTERM)`, waits `TERM_TIMEOUT_S = 10`,
  then `killpg(server_pgid, SIGKILL)`. Only the server's group is ever signalled.
- The server's SIGTERM handler runs `stop_controllers()`, which stops the 4 controllers
  sequentially with up to 5 s each (TERM, wait 5 s, KILL), so worst case ~20 s, longer
  than the agent's 10 s. When the agent SIGKILLs the server partway through, the
  controllers not yet stopped (the last ones in the list are statemachine and recorder,
  which matches what was observed) keep running in their own groups and are reparented
  to init.
- The same happens if the server crashes, or exits through any path that skips
  `stop_controllers()`. The agent has no monitor loop. A dead server stays in
  `_spheros` with `alive: false` until a DELETE, and nothing ever looks at its controllers.
- systemd `KillMode=mixed` kills the whole service cgroup when the agent stops, so
  stopping or restarting the agent already cleans up. The leak happens while the agent
  keeps running (DELETE /spawn/<name>, or a server dying), which is the deploy case.

### Why the server uses setpgrp per controller
The comment says "for proper cleanup": `killpg` on a controller's group reaches both the
`ros2 run` wrapper and the python node under it. Per-controller groups also mean that a
Ctrl+C in a terminal running the server by hand reaches only the server, which then does
an ordered stop with the device controller first, so BLE disconnects first. That is a
real (small) benefit for the coordinator's local `add_sphero` path
(multirobot_webapp.py:930), which also runs this server. So I will NOT change the
server's process-group layout.

### Chosen design: option (b), find a robot's processes by the spawn-id env marker
- `SPHERO_SPAWN_ID` is already injected by the agent. Every descendant (the `ros2 run`
  wrappers, the controller nodes, `ros2 bag record`) inherits it because none of the
  Popen calls passes `env=`.
- `/proc/<pid>/environ` holds the env a process was exec'd with. It does not change
  later and is readable for same-uid processes. Scanning it finds every process of a
  given spawn, whatever its pgid or parent, including processes already reparented to
  init.
- The agent signals the matched PIDs directly with `os.kill`, not their pgids and not
  `pkill -f`. Only processes carrying this exact spawn's uuid can be hit. The agent's own
  PID is excluded.
- Option (a) (one group per robot) would change the server's layout and would still miss
  any child that calls setsid/setpgrp. Option (c) (cgroups/systemd-run scopes) is
  overkill. Option (b) does not depend on any layout and needs no change to the server.

## Detailed Plan

### Step 1: Marker scan + sweep helpers in manager.py
- Action: add module-level helpers:
  - `find_spawn_pids(spawn_id=None) -> list[int]`: iterate `/proc/[0-9]*`, read
    `environ` (skip PermissionError/FileNotFoundError/ProcessLookupError, zombies with
    empty environ, and `os.getpid()`), and match `SPHERO_SPAWN_ID=<spawn_id>` exactly.
    `spawn_id=None` matches any non-empty value (used only for the startup sweep).
  - `kill_spawn(spawn_id, term_timeout=SWEEP_TERM_TIMEOUT_S) -> list[int]`: SIGTERM all
    matched PIDs, poll every 0.2 s until none match or the timeout runs out (default 5 s),
    then SIGKILL whatever is left and poll briefly (2 s) until gone. Returns the PIDs it
    signalled, for logging.
- Files: src/sphero_worker_agent/sphero_worker_agent/manager.py
- Expected outcome: a precise, layout-independent way to reap a robot.

### Step 2: teardown() keeps the graceful order, then guarantees
- Action: unchanged first phase: `killpg(server, SIGTERM)` so the server's
  `stop_controllers()` stops the device controller first (graceful BLE disconnect), wait
  `TERM_TIMEOUT_S`, then SIGKILL the server group. New second phase, run in `finally` so
  it also runs on exceptions: `kill_spawn(entry['spawn_id'])`, which SIGTERMs any
  surviving marked process (a still-running device controller gets a chance to
  disconnect), then SIGKILLs. Log the swept PIDs to the agent's stdout/journal. Then
  `_reap()` as today.
- I will leave TERM_TIMEOUT_S at 10. The second phase is now the guarantee, so a longer
  wait is not needed for correctness. (Optional, not planned: raise it to ~25 so the
  server usually finishes its own ordered stop. Note that `teardown_all` is sequential,
  so 4 robots x 25 s would go past systemd `TimeoutStopSec=30`. systemd's cgroup kill
  is the backstop there.)
- Files: manager.py

### Step 3: Sweep a tree whose server died unexpectedly
- Action: add `SpheroProcessManager.sweep_dead()`. For each entry whose server
  `process.poll()` is not None and that is not already swept, run
  `kill_spawn(spawn_id)` and set `entry['swept'] = True`. The entry stays in
  `_spheros`, so `/status` still reports `alive: false` and the coordinator's existing
  DELETE flow is unchanged (that API change is deliberately avoided). The kill runs
  outside the lock (copy the candidate list under the lock).
- Wire it in agent.py `main()`: change `stop.wait()` to
  `while not stop.wait(SWEEP_PERIOD_S): manager.sweep_dead()` with a 5 s period and a
  try/except that logs the error, so a failed sweep can never kill the agent.
  `create_app` is not touched.
- Files: manager.py, agent.py

### Step 4: Startup orphan sweep
- Action: in agent `main()`, before serving, call `kill_spawn(None)` once and log the
  count. At startup the agent owns nothing, so any same-uid process carrying a
  `SPHERO_SPAWN_ID` is a leftover from an earlier agent run (for example a manual
  `ros2 run` run of the agent, where systemd's cgroup kill does not apply). This
  is trivial with the marker approach. It only runs in `main()`, never in unit-test
  managers.
- Risk check: no other process on a worker sets SPHERO_SPAWN_ID. Only manager.py sets
  it; grep confirms. The coordinator's local path on rpi5 does not set it, and the agent
  does not run on rpi5.
- Files: agent.py

### Step 5: Tests (real dummy processes, no hardware)
- Files: src/sphero_worker_agent/test/test_manager.py (append tests)
- A fake "server" script that starts 2 to 3 `sleep 300` children, each with
  `start_new_session=True` (its own pgid, like the real controllers), and writes their
  PIDs to a file. Variants:
  1. Server ignores SIGTERM (simulates a hung stop_controllers): `teardown()` leaves no
     child alive and returns success.
  2. Server exits on SIGTERM without stopping its children (simulates a crash during
     stop): all children are reaped.
  3. Server exits on its own after spawning children: `sweep_dead()` reaps the children,
     the entry stays with `alive: false`, and a later `teardown()` succeeds.
  4. Isolation: a `sleep` with a different SPHERO_SPAWN_ID, and one with no marker, both
     survive a teardown and the startup sweep (`kill_spawn(None)` is tested against a
     spawn id set only in that test's processes. For the "None" case, assert only that
     the marked dummy dies and the unmarked one survives).
  5. A child that ignores SIGTERM is SIGKILLed after the sweep timeout (patched short).
- The existing tests stay green.
- Commands:
  - `cd src/sphero_worker_agent && python3 -m pytest test -q`
  - `cd src/sphero_instance_controller && python3 -m pytest --noconftest test -q`
    (regression only, no code change there)

### Step 6: Local end-to-end on rpi5 (no fleet)
- Action: run the real agent on 127.0.0.1 with an alternate port, a scratch log dir,
  `WORKER_CONNECT_QUEUE=0`, and `WORKER_AGENT_LAUNCH_CMD` pointing at the dummy tree
  script. Use curl to POST /spawn, then kill -9 the dummy server and watch the 5 s sweep
  reap its children. Spawn again, DELETE, and confirm `ps` shows no marked process. Then
  SIGTERM the agent. Nothing touches BLE or the real agents.
- Commands: `ps -eo pid,ppid,pgid,cmd` plus a /proc environ grep for the test uuid.

### Step 7: Build
- `colcon build --packages-select sphero_worker_agent` (workers share rpi5's install/
  over NFS). This does not restart anything.

## Expected Outcomes
- DELETE /spawn/<name>, a crashed server, and agent shutdown all leave zero processes
  carrying that robot's spawn id.
- The graceful order (server SIGTERM, then the device controller's BLE disconnect)
  happens first as it does today. The marker sweep is the fallback that guarantees
  nothing is left.
- No change to sphero_instance_controller, the HTTP API, or /status shape.

## Potential Risks & Considerations
- Each teardown with survivors gets up to 5 s more (sweep TERM timeout). It is 0 s when
  the server already cleaned up.
- If a future child scrubs its env (`env={}`), it would escape the marker. No current
  code does this. I will document the contract in the manager docstring and README, and
  leave the server file alone because it has uncommitted recorder changes.
- PID reuse between the scan and the kill is theoretically possible, but the window is
  ~ms and the PID is re-matched against the uuid on each poll.
- `/proc` scan cost: ~300 processes on a Pi4, about 1 ms. A 5 s period is negligible.
- Coordinator local-spawn path (multirobot_webapp.py `add_sphero` without a worker
  registry) has the same orphan risk on rpi5. It is out of scope and flagged for a
  follow-up.
- Docs: update src/sphero_worker_agent/README.md teardown section (a few lines).

## Testing Plan
- Steps 5 and 6 above. After approval and deploy, the user restarts each agent and
  checks with a live spawn/DELETE cycle:
  `for h in 11 12 13 14; do ssh 10.0.0.$h 'grep -l SPHERO_SPAWN_ID /proc/[0-9]*/environ 2>/dev/null | wc -l'; done`
  This should be 0 after DELETE.

## Approval Status
- [x] Waiting for user approval
- [x] Approved (relayed by coordinator, 2026-11-18)
- [x] Executed 2026-11-18; deviation: teardown marks its entry swept so the 5 s sweep_dead loop does not sweep the same tree concurrently (found in e2e)
