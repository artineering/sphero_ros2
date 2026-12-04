# Per-Sphero Run Recorder Node (configureRun / startRun / endRun / publishRun)

**Created:** 2026-11-18T18:12:59Z
**Status:** Approved 2026-11-18 with user decisions; IMPLEMENTED + built + smoke-tested on rpi5 (no robots). NOT committed -- awaiting live fleet test.

## Task Description

User request (verbatim): "add a rosbag recorder node to each sphero instance - it should have a
configureRun, startRun, endRun and publishRun api. configureRun should setup a new rosbag with a
timestamped name on the microsd card. publishrun should move the rosbag to the shared ssd drive"

## Analysis (verified from code and the live fleet)

- **Per-Sphero tree.** `sphero_worker_agent` (manager.py) runs
  `ros2 run sphero_instance_controller sphero_instance_websocket_server.py <name> <port>`. The
  websocket server's `start_controllers()` (sphero_instance_websocket_server.py:339) `Popen`s the
  device, task and state-machine controllers, each in its own process group (`os.setpgrp`), and
  `stop_controllers()` (:402) `killpg`s each of them. A recorder process belongs in this list: a
  fourth `Popen` and a fourth entry in the stop loop. No launch file exists for the tree.
- **Package.** `sphero_instance_controller` is **ament_cmake** (rosidl generates its msgs). Python
  executables are listed under `install(PROGRAMS ...)` in CMakeLists.txt. It has no `srv/` dir yet.
- **Topic names** (`name_safe = sphero_name.replace('-', '_')`): `/sphero/<name_safe>/{roll,
  motion_cmd,status,state,sensors,battery,collision,heading,led,matrix,speed,spin,stop,task,
  task/status,state_machine/*,ir,obstacle,tap,...}` and `/localization/<name_safe>/position`.
  I did not find a `heading_offset` publisher under `src/` (it may only exist in the overhead
  tracker or not at all), so the regex below catches it if it exists and costs nothing if not.
- **rosbag2.** rpi5 has `rosbag2`, `rosbag2_py`, `rosbag2_transport`, `rosbag2_storage_mcap`,
  `rosbag2_storage_sqlite3`, `rosbag2_interfaces` (0.33.1). **I checked all four workers
  (10.0.0.11-14) over ssh: each has `rosbag2`, `rosbag2_py`, `rosbag2_transport`,
  `rosbag2_storage_mcap` under their own `/opt/ros/rolling`.** Nothing to install. The CLI has
  `--start-paused` and `--node-name`. The recorder exposes `~/resume` (`rosbag2_interfaces/Resume`).
  Existing workspace convention is mcap (`scripts/record_localization.sh`, `patrol_record.py`).
- **Disks.** Workers: `/` is `/dev/mmcblk0p2` (microSD, ext4, 58G, ~44G free). `/home/svaghela` is
  local; only `/home/svaghela/sphero_ros2` is the NFS4 mount from rpi5. rpi5: `/` is NVMe (235G, 195G
  free). The only current rpi5 export is `/home/svaghela/sphero_ros2` to `10.0.0.0/24` (rw,
  no_root_squash). Same uid (1000) on both sides.
- **Resources.** Pi4 = 4 cores, 3.7 GB RAM, ~3 GB available. That leaves room for 4 extra recorder
  processes per Pi (each `ros2 bag record` is roughly 60-100 MB).

## Design decisions

### 1. Where it lives
A new node `sphero_instance_recorder_node.py` in **`sphero_instance_controller`**. It is
spawned by `sphero_instance_websocket_server.start_controllers()` next to the other three, with
`-p sphero_name:=<name>`. Not a new package, because it shares the per-instance lifecycle and naming.
The recorder is kept out of the device controller (single-threaded, blocking spherov2) and out of the
task controller (layering).

### 2. API: four services under `/sphero/<name_safe>/recorder/`
ROS names are snake_case by convention:

| User name    | Service                                   | Type               |
|--------------|-------------------------------------------|--------------------|
| configureRun | `/sphero/<name_safe>/recorder/configure_run` | `std_srvs/Trigger` |
| startRun     | `/sphero/<name_safe>/recorder/start_run`     | `std_srvs/Trigger` |
| endRun       | `/sphero/<name_safe>/recorder/end_run`       | `std_srvs/Trigger` |
| publishRun   | `/sphero/<name_safe>/recorder/publish_run`   | `std_srvs/Trigger` |

`Trigger` returns `success` and `message`. On success, `message` is the bag path: the local path for
configure/start/end and the SSD path for publish. This needs no new interface files. If the user
wants a shared fleet run id (Open Question 1), replace configure_run with a custom
`sphero_instance_controller/srv/ConfigureRun.srv`:
```
string run_id      # optional; empty => timestamp only
---
bool success
string message
string bag_path
```
That would also add `srv/` and a `rosidl_generate_interfaces` entry to CMakeLists.txt. **Not
included unless the user asks for it.**

**State machine** (kept in the node, one active bag at a time):
```
IDLE --configure--> CONFIGURED --start--> RECORDING --end--> ENDED --publish--> IDLE
                       |                                       ^
                       +---------------end (abort)-------------+
ENDED --configure--> CONFIGURED   (an unpublished bag stays on the microSD; the response warns)
```
An invalid transition returns `success=false` and `message="cannot <op> in state <STATE>"`, and
leaves the state unchanged. A failed publish leaves the state at ENDED so the publish can be
retried.

### 3. Recording mechanism: subprocess `ros2 bag record`, not in-process `rosbag2_py.Recorder`
Reasons:
- `rosbag2_py.Recorder.record()` blocks and brings its own rclcpp context and signal handling into
  an rclpy process. Stopping it cleanly with `cancel()` from a service callback is fragile across
  Rolling releases. A crash in the recorder would also take the service node down with it.
- The workspace already runs the CLI as a subprocess (`scripts/patrol_record.py`: Popen, SIGINT,
  then wait). This is the same pattern.
- **`--start-paused` matches configureRun literally.** configureRun spawns
  `ros2 bag record -s mcap --start-paused --node-name bag_recorder_<name_safe> -o <path> -e <regex>`.
  That creates the bag and lets DDS discovery and subscription matching finish ahead of time.
  startRun then calls `/bag_recorder_<name_safe>/resume` (`rosbag2_interfaces/Resume`), so no
  messages are lost at the start while subscriptions match.
- endRun sends SIGINT to the child and waits up to 15 s, then SIGKILL. It then checks that
  `<bag>/metadata.yaml` exists. If it doesn't, endRun still moves to ENDED and returns
  `success=false` with a warning message, because the mcap data is still readable without a
  summary.
- Topic regex: `^/sphero/<name_safe>/.*|^/localization/<name_safe>/.*`. A regex is used rather
  than a fixed list because the localization topic only appears after the robot links. This
  matches the reasoning in record_localization.sh.
- Child lifecycle: the child is started **without** `setpgrp`, so it shares the recorder node's
  process group and the websocket server's `killpg` reaches it. On node shutdown, if the child is
  alive, the node sends SIGINT and waits first.

### 4. Timestamped naming on the microSD
- Base dir: `~/sphero_runs` (`/home/svaghela/sphero_runs`), set by the ROS parameter
  `local_dir`. It is local ext4 on the microSD and **not** under the NFS-mounted `sphero_ros2`. The
  node creates it with `os.makedirs(exist_ok=True)`.
- Bag name: `<sphero_name>_<UTC YYYYmmdd_HHMMSS>Z`, e.g. `SB-3660_20261118_181259Z` (a directory
  containing `*.mcap` and `metadata.yaml`). This uses UTC so bags from different Pis sort together.
  configure fails if the path already exists (two configures in the same second).

### 5. publishRun: copy to the rpi5 SSD over NFS, verify, then delete
- Destination: `/home/svaghela/sphero_ros2/recordings/runs/<bag_name>/`, set by the ROS parameter
  `publish_dir`. **Recommended:** it is already exported and mounted at the same path on every
  worker, it is physically on the rpi5 NVMe, and `recordings/` already holds the lab recordings.
  It requires no provisioning.
  - Alternative: a dedicated export such as `/home/svaghela/sphero_runs_ssd` (or `/srv/sphero_runs`)
    plus an `/etc/exports` line and an fstab entry on 4 Pis. That keeps bags out of the git
    workspace, which is the concern in record_localization.sh. Note that `recordings/` is not
    gitignored today and shows as untracked. This is Open Question 2.
- Move semantics: it crosses filesystems (microSD to NFS), so `os.rename` can't be used.
  1. `shutil.copytree(src, <dest>.partial)`
  2. Verify: same file list and byte sizes as the source. Size is used instead of a hash to keep
     publish fast on a Pi4 over NFS. Then `os.rename(<dest>.partial, <dest>)`, which is atomic
     because both are on the same NFS filesystem.
  3. `shutil.rmtree(src)` only after the rename succeeds.
  - If any step fails: remove the `.partial`, keep the local bag, stay ENDED, and return
    `success=false` with the error. If the destination already exists, refuse rather than
    overwrite.
  - If the instance runs on rpi5 itself (local spawn), the copy still works. It is just a
    same-disk copy.
- The copy blocks the service callback (seconds for typical bags). This is acceptable because the
  recorder node does nothing else. Callers should use a generous timeout.

### 6. Fleet-wide triggers (optional follow-up, NOT included)
A coordinator call that fans out the four services to every deployed Sphero (for example a
`multirobot_webserver` REST endpoint or a small `scripts/fleet_run.py`). This is not trivial to do
well (it needs a shared run id and partial-failure reporting), so it is deferred. Manual fan-out
works today with a shell loop over `ros2 service call`.

## Detailed Plan

### Step 1: Recorder node
- Files: **create** `src/sphero_instance_controller/sphero_instance_controller/sphero_instance_recorder_node.py`
  (about 150 lines). Parameters: `sphero_name` (required), `local_dir`
  (default `~/sphero_runs`), `publish_dir` (default `/home/svaghela/sphero_ros2/recordings/runs`).
  Node name: `sphero_recorder_<name_safe>`. It has 4 Trigger services, a `Resume` client, the
  state enum, and Popen management.
- Expected outcome: `ros2 run sphero_instance_controller sphero_instance_recorder_node.py --ros-args -p sphero_name:=SB-3660` runs on its own.

### Step 2: Build wiring
- Files: **modify** `src/sphero_instance_controller/CMakeLists.txt` to add the node to
  `install(PROGRAMS ...)`. **Modify** `src/sphero_instance_controller/package.xml` to add
  `<exec_depend>std_srvs</exec_depend>`, `<exec_depend>rosbag2_interfaces</exec_depend>` and
  `<exec_depend>rosbag2</exec_depend>`.
- Commands: `colcon build --packages-select sphero_instance_controller` on rpi5 only. Workers share
  `install/` over NFS.

### Step 3: Spawn it in the per-Sphero tree
- Files: **modify** `src/sphero_instance_controller/sphero_instance_controller/sphero_instance_websocket_server.py`.
  Add `self.recorder_process` in `__init__`, add a fourth `Popen` in `start_controllers()` after the
  SM controller (same style, `preexec_fn=os.setpgrp`), and add it to the `stop_controllers()` loop.
  The worker agent needs no change.

### Step 4: Docs
- Files: **modify** `doc/package.md` to add the node and its 4 services under sphero_instance_controller.

### Step 5: Tests
- Files: **create** `src/sphero_instance_controller/test/test_recorder_node.py`. This is a pytest
  for the pure helpers: bag-name format, the transition table, and publish copy+verify+delete
  against tmp dirs including a simulated copy failure. It does not need a robot.

## Testing Plan
1. Unit: `python3 -m pytest src/sphero_instance_controller/test/test_recorder_node.py`.
2. rpi5 standalone: run the node, then `ros2 topic pub /sphero/SB_TEST/status std_msgs/String ...`
   at 5 Hz, and run
   `ros2 service call /sphero/SB_TEST/recorder/{configure_run,start_run,end_run,publish_run} std_srvs/srv/Trigger`.
   Check that `ros2 bag info` on the published bag shows the messages, that the local bag is gone,
   and that invalid orders (start before configure, publish while recording) return false.
3. Worker: deploy one Sphero via the dashboard. Check `ros2 node list` shows
   `sphero_recorder_SB_xxxx`. Run the 4 calls from rpi5. The bag appears in
   `~/sphero_runs` on the Pi4 during the run, then in `recordings/runs/` on rpi5 after publish.
   Check that `/localization/<name>/position` is in the bag.
4. Teardown: delete the Sphero while RECORDING. The recorder child must exit (no orphan
   `ros2 bag` in `ps`) and the bag must still be readable with `ros2 bag info`.
5. Load: 4 Spheros on one Pi recording at once. Watch `top` for CPU and RAM, and check that BLE
   behaviour is unchanged. Per [[feedback_test_before_commit]], the user live-tests before any commit.

## Potential Risks & Considerations
- **CPU on Pi4.** `/sensors` and `/state` are the chattiest topics. 4 recorders per Pi adds load
  next to BLE. Measure in Step 5 of the testing plan. Fallback: drop `/sensors` with `--exclude-regex`.
- **Clock skew** between Pis affects cross-robot alignment. Bags use receive time on each host, so
  check that chrony/NTP is synced.
- **Hard kill** (SIGKILL after the 5 s stop timeout) may leave an mcap without a summary. It is
  still recoverable.
- **Unpublished bags** pile up on the microSD if publish is never called. This is visible in the
  configure warning, and no auto-cleanup is added.
- **NFS write while the coordinator is busy.** Publishing 16 bags at once all go to the rpi5 NVMe
  over GbE. This is fine for expected sizes (MBs).

## Open Questions for the user
1. **Fleet-synchronized runs:** should one run share a run id across all Spheros (folder
   `runs/<run_id>/<sphero>_<ts>/`)? If yes, configure_run takes a `run_id` (custom srv). If no,
   use plain Trigger.
2. **SSD destination:** is `/home/svaghela/sphero_ros2/recordings/runs/` OK (no provisioning, but
   inside the git workspace), or should there be a dedicated NFS export outside the repo (new export
   plus fstab on 4 Pis)? Should `recordings/` be gitignored?
3. **Topic set:** is everything under `/sphero/<name>/` plus `/localization/<name>/` right? Or a
   narrower list such as roll, motion_cmd, status, state, sensors and position, to save Pi4 CPU?
   Should fleet topics (`/fleet/policy`, overhead detections) go in each robot's bag? They would be
   duplicated 16 times, so I suggest keeping them out and recording them on rpi5 instead.
4. **Storage format:** mcap is assumed, matching existing scripts and Foxglove. Is that OK?
5. **Local dir:** is `~/sphero_runs` on the microSD OK?
6. **Retention:** after publish, should the local copy be deleted (the plan says yes, because
   "move" was requested) or kept as a backup?
7. **Who calls the API:** only `ros2 service call` / scripts for now, or does the dashboard need
   buttons (web_expert follow-up)?

## Files
- Create: `src/sphero_instance_controller/sphero_instance_controller/sphero_instance_recorder_node.py`
- Create: `src/sphero_instance_controller/test/test_recorder_node.py`
- Modify: `src/sphero_instance_controller/CMakeLists.txt`
- Modify: `src/sphero_instance_controller/package.xml`
- Modify: `src/sphero_instance_controller/sphero_instance_controller/sphero_instance_websocket_server.py`
- Modify: `doc/package.md`

## Approval Status
- [x] Approved (2026-11-18)
- [x] Executed (uncommitted; live fleet test pending)

## Implementation record (2026-11-18)

### User decisions
1. Shared run id across a policy -> `ConfigureRun.srv` with `run_id` (empty = standalone bag).
2. SSD dest `recordings/runs/` approved; added to `.gitignore`.
3. Per-sphero topics `/sphero/<n>/*` + `/localization/<n>/*`. Tracker topics go to ONE central bag on
   rpi5 written directly to the SSD.
4. mcap, `~/sphero_runs`, delete local after publish.
5. Trigger = fleet policy `record` flag.

### Policy integration findings
- `/fleet/policy` (`multirobot_msgs/FleetPolicy`, latched transient_local) has NO publisher in code;
  it is pushed by the operator via `ros2 topic pub`. Subscribers: task controller (cues).
- Its lifecycle is: broadcast `active=true` (optional synced start at `now + start_offset`) ->
  revoke `active=false`. Mapped: broadcast with `record=true` -> configure_run(run_id) + start_run
  immediately; revoke / `record=false` / robot dropped from members / re-broadcast with a new stamp
  -> end_run + publish_run.
- The webserver's batched deploy/staggered release does not touch the policy, so it is not a hook.
- Recorder subscribes `/fleet/policy` itself (not via the task controller), so the robot control
  stack is untouched; the services remain usable manually.
- Field added: `bool record` (bool, matching `enable_*` fields; operator writes `record: true`).
- Run id = `<policy_id>_<UTC header.stamp, else now>` derived from the latched message, so every
  member and the central recorder agree without a coordinator. No time in the msg -> not recorded
  (error logged).
- Raw video: `publish_raw_jpeg` creates the publisher at tracker startup, so a runtime policy flag
  cannot flip it. Central bag records whatever `/overhead_tracker_node/*` exists: annotated
  compressed always; raw camera only if the tracker was launched with `publish_raw_jpeg:=true`.

### Files
- Create `src/sphero_instance_controller/sphero_instance_controller/sphero_instance_recorder_node.py`
- Create `src/sphero_instance_controller/srv/ConfigureRun.srv`
- Create `src/sphero_instance_controller/test/test_recorder_node.py`
- Modify `src/sphero_instance_controller/CMakeLists.txt`, `package.xml`
- Modify `src/sphero_instance_controller/sphero_instance_controller/sphero_instance_websocket_server.py`
- Modify `src/multirobot_msgs/msg/FleetPolicy.msg` (+`bool record`)
- Modify `src/overhead_tracking/launch/overhead_tracking.launch.py` (+central recorder), `package.xml`
- Modify `.gitignore`, `doc/package.md`

### Verification done
- `colcon build --packages-select multirobot_msgs sphero_instance_controller overhead_tracking` OK.
- pytest: test_recorder_node.py (11) + test_policy_sync_start.py (12) = 23 passed.
- rpi5 smoke (ROS_DOMAIN_ID=77, temp dirs): invalid transitions rejected; manual
  configure/start/end/publish -> bag moved, local removed, 2 topics recorded; policy record=true ->
  `<run_id>/SB-TEST_*` + `<run_id>/central_*` in one folder, closed on revoke; SIGTERM of the
  instance process group mid-recording -> no orphan `ros2 bag`, bag readable.

### Follow-ups (not done)
- web_expert: dashboard toggle / policy composer with `record` (no UI publishes policies today).
- Fleet-wide manual triggers (service fan-out) -- not needed while the policy is the trigger.
