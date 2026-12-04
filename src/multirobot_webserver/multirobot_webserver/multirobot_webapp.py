#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Multi-Robot Web Application.

This is a standalone Flask application (not a ROS2 node) that manages
multiple Sphero instances through their individual WebSocket servers.
"""

import json
import math
import os
import re
import socket
import subprocess
import threading
import time
import signal
import uuid
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from typing import Dict, List, Optional
from pathlib import Path

import requests
from flask import Flask, render_template, request, jsonify
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import Point, PoseStamped
from multirobot_msgs.msg import FleetRobot, FleetState

from multirobot_webserver.worker_registry import WorkerRegistry
from multirobot_webserver.deploy_job import DeployJob, plan_batches
from multirobot_webserver.battery_sweep import (
    BatteryCache, BatterySweep, robot_fields)

# Marker pool: 16 LED-matrix markers (8 hues x {filled, ring}). Allocation
# Worker launcher-agent HTTP client tuning. (connect, read) seconds — every
# agent call MUST pass this so a dead/slow Pi can never hang the webserver.
AGENT_TIMEOUT = (3, 5)
# BLE scan fan-out (GET /api/scan -> each worker's GET /scan). Duration is
# clamped server-side. The worker may wait up to duration+5 s for its BLE
# connect lock and then scan for duration s, so the per-worker read timeout is
# 2*duration + SCAN_TIMEOUT_MARGIN.
SCAN_DEFAULT_SEC = 4.0
SCAN_MIN_SEC = 1.0
SCAN_MAX_SEC = 10.0
SCAN_CONNECT_TIMEOUT = 3
SCAN_TIMEOUT_MARGIN = 7.0
# Battery sweep (each worker's POST /battery): the worker waits up to 30 s for
# its BLE lock, finds (5 s), connects (10 s + 5 s slack) and reads (3 s per
# command), so one read is bounded well inside this.
BATTERY_READ_TIMEOUT = (3, 75)
# Liveness cache TTL (seconds): remote-instance status is derived from a cached
# per-worker GET /status so per-request listing can't stall on a dead agent.
AGENT_STATUS_TTL = 2.0
# Local-instance health cache. Each local instance exposes GET /api/status with
# real BLE telemetry (controller_ready, connected); we cache it so the /spheros
# listing can't stall on a slow/unanswering instance. (connect, read) timeout
# keeps a hung instance from blocking the request.
INSTANCE_HEALTH_TTL = 2.0
INSTANCE_HEALTH_TIMEOUT = (2, 3)
# Grace window (seconds) after spawn during which a local instance with no BLE
# telemetry yet reads 'connecting' rather than 'failed'. Measured from spawn, so
# it must cover the worst-case *serialized* batch: per-host BLE connects are
# serialized through a file lock (BLE_CONNECT_LOCK_TIMEOUT=90s) and the 'connected'
# heartbeat -- the telemetry FleetNode honors -- starts only after a
# successful connect. In a one-host batch deploy, units deep in the lock queue
# can't begin connecting for tens of seconds, so a flat 45s falsely latched them
# to 'failed' seconds before they connected. Widened to accommodate a realistic
# queued batch (multiple units x up to 90s each) before declaring failure.
INSTANCE_CONNECT_WINDOW = 180.0
# Heartbeat freshness (seconds): a Sphero reads 'running' only if FleetNode
# received a /sphero/<name>/status heartbeat within this window. The device
# controller's heartbeat timer only fires while the BLE link is live, so a stale last_seen means the link is
# down -- the real liveness signal, uniform for local AND remote instances.
#
# MUST stay at least ~3x the device controller's `heartbeat_rate` (5 s, declared
# in sphero_instance_device_controller_node.py). They live in different packages
# with nothing tying them together, which is exactly how they drifted apart:
# briefly set to 3.0 on 2026-09-21, which is SHORTER than one heartbeat period,
# so the heartbeat alone could never hold a robot at 'running' and the dashboard
# silently became dependent on the sensor stream -- any BLE stall or sensor
# dropout flipped a perfectly healthy robot to 'failed'. If the heartbeat rate
# ever changes, change this with it.
HEARTBEAT_FRESH_SEC = 15.0
# Explicit link-down states the device controller publishes on /status
# (connection_state) the moment the BLE link drops. They override freshness
# immediately; HEARTBEAT_FRESH_SEC above remains the fallback for silent
# failures (killed process, worker off the network) and for older device
# controllers that never send these states.
LINK_DOWN_STATES = ('reconnecting', 'disconnected')
# Fleet-wide BLE hold release, published by FleetNode (std_msgs/String JSON
# {seq, stamp, spawn_ids, reason}). See deploy_job.py.
FLEET_RELEASE_TOPIC = '/fleet/ble_release'
# Pre-connect states: the controller beacons these (~1 Hz) from process start
# ('initializing') and once it holds the per-host BLE connect lock
# ('connecting'), until 'connected'. They prove the process is alive but NOT
# that the link is up, so they never refresh last_seen.
PRE_CONNECT_STATES = ('initializing', 'connecting')

# Broadcast fan-out tuning. (connect, read) per-POST timeout so a dead/slow unit
# can never block the others; worker pool capped at the fleet ceiling (16 units /
# channel tags). Fan-out is parallel, so worst-case wall time is one read timeout.
BROADCAST_POST_TIMEOUT = (3, 5)
BROADCAST_MAX_WORKERS = 16

# Batched deploy: how many finished jobs to keep for GET /api/deploy_jobs.
DEPLOY_JOBS_KEPT = 10


class DeployBusy(RuntimeError):
    """A deploy job is already running (HTTP 409)."""

    def __init__(self, job_id: str):
        super().__init__(f'deploy job {job_id} is already running')
        self.job_id = job_id

# Robot-to-robot IR channel pairs, one (near, far) per broadcaster. Max 4
# broadcasters; the server assigns pairs in payload order (source of truth).
IR_CHANNEL_PAIRS = [(0, 1), (2, 3), (4, 5), (6, 7)]


def quat_to_yaw_deg(x: float, y: float, z: float,
                    w: float) -> Optional[float]:
    """Yaw (rotation about +z) of a quaternion, in degrees, (-180, 180].

    Returns None for the all-zero quaternion and for the identity, which the
    overhead tracker publishes before a robot's first LED heading fix (it
    cannot be told apart from a real heading of exactly 0).
    """
    if x == 0.0 and y == 0.0 and z == 0.0 and (w == 0.0 or abs(w) == 1.0):
        return None
    return math.degrees(math.atan2(2.0 * (w * z + x * y),
                                   1.0 - 2.0 * (y * y + z * z)))


def merge_scan_results(results: List[Dict], exclude) -> List[Dict]:
    """
    Merge per-worker scan results into one list keyed by robot name.

    `results` are _agent_scan() dicts ({'name' (registry worker), 'ok',
    'robots'}); only ok ones contribute. Names in `exclude` are dropped. Each
    robot keeps its strongest RSSI and the worker that heard it best; `seen_by`
    lists every hearing worker as {worker, rssi}. Sorted strongest first,
    unknown RSSI last.
    """
    merged: Dict[str, Dict] = {}
    for res in results:
        if not res.get('ok'):
            continue
        worker = res['name']
        for robot in res.get('robots') or []:
            if not isinstance(robot, dict):
                continue
            name = str(robot.get('name') or '').strip()
            if not name or name in exclude:
                continue
            rssi = robot.get('rssi')
            rssi = int(rssi) if isinstance(rssi, (int, float)) else None
            entry = merged.setdefault(name, {'name': name, 'rssi': None,
                                             'best_worker': None,
                                             'seen_by': []})
            entry['seen_by'].append({'worker': worker, 'rssi': rssi})
            if rssi is not None and (entry['rssi'] is None
                                     or rssi > entry['rssi']):
                entry['rssi'] = rssi
                entry['best_worker'] = worker
            elif entry['best_worker'] is None:
                entry['best_worker'] = worker

    def _key(item):
        return (item['rssi'] is None, -(item['rssi'] or 0))

    for entry in merged.values():
        entry['seen_by'].sort(key=lambda s: (_key(s), s['worker']))
    return sorted(merged.values(), key=lambda e: (_key(e), e['name']))


# Named scan groups (DEPLOY modal NEARBY picker). Stored server-side in a JSON
# file outside install/ so a rebuild can't wipe it; shared by every browser.
# Format: {"groups": {"<name>": ["SB-xxxx", ...]}}.
SCAN_GROUPS_ENV = 'SPHERO_SCAN_GROUPS_FILE'
SCAN_GROUPS_DEFAULT = '~/.config/sphero_ros2/scan_groups.json'
SCAN_GROUP_NAME_MAX = 40
SCAN_GROUP_MAX_ROBOTS = 64
SCAN_GROUPS_MAX = 50
SPHERO_NAME_RE = re.compile(r'^[A-Za-z0-9]{2}-[A-Za-z0-9]{2,8}$')
_scan_groups_lock = threading.Lock()


def scan_groups_path() -> Path:
    """Groups file path; env SPHERO_SCAN_GROUPS_FILE overrides the default."""
    return Path(os.path.expanduser(
        os.environ.get(SCAN_GROUPS_ENV) or SCAN_GROUPS_DEFAULT))


def _read_scan_groups(path: Path) -> Dict[str, List[str]]:
    """Read groups; missing file -> {}. A corrupt file is moved aside
    (<file>.corrupt-<epoch>) with a warning and also reads as {}."""
    try:
        with open(path, 'r', encoding='utf-8') as f:
            data = json.load(f)
        groups = data['groups']
        if not isinstance(groups, dict) or not all(
                isinstance(k, str) and isinstance(v, list)
                and all(isinstance(n, str) for n in v)
                for k, v in groups.items()):
            raise ValueError('bad groups shape')
        return groups
    except FileNotFoundError:
        return {}
    except (OSError, ValueError, KeyError, TypeError) as exc:
        aside = path.with_name(f'{path.name}.corrupt-{int(time.time())}')
        try:
            os.replace(path, aside)
            print(f'⚠️  scan groups file {path} unreadable ({exc}); '
                  f'moved aside to {aside}')
        except OSError as mv_exc:
            print(f'⚠️  scan groups file {path} unreadable ({exc}); '
                  f'could not move aside: {mv_exc}')
        return {}


def _write_scan_groups(path: Path, groups: Dict[str, List[str]]):
    """Atomic write: temp file in the same dir, then os.replace."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), prefix='.scan_groups.',
                               suffix='.tmp')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            json.dump({'groups': groups}, f, indent=2, sort_keys=True)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def validate_scan_group(name, robots):
    """Return (clean_name, sorted_unique_robots); raise ValueError(msg)."""
    if not isinstance(name, str) or not name.strip():
        raise ValueError('group name is required')
    name = name.strip()
    if len(name) > SCAN_GROUP_NAME_MAX:
        raise ValueError(f'group name must be 1-{SCAN_GROUP_NAME_MAX} chars')
    if not isinstance(robots, list) or not robots:
        raise ValueError('robots must be a non-empty list')
    clean = set()
    for r in robots:
        if not isinstance(r, str) or not SPHERO_NAME_RE.match(r.strip()):
            raise ValueError(f'invalid robot name: {str(r)[:40]!r}')
        clean.add(r.strip())
    if len(clean) > SCAN_GROUP_MAX_ROBOTS:
        raise ValueError(f'at most {SCAN_GROUP_MAX_ROBOTS} robots per group')
    return name, sorted(clean)


def list_scan_groups() -> Dict[str, List[str]]:
    with _scan_groups_lock:
        return _read_scan_groups(scan_groups_path())


def put_scan_group(name, robots) -> Dict[str, List[str]]:
    """Create/overwrite a group. Raises ValueError on bad input or cap."""
    name, robots = validate_scan_group(name, robots)
    with _scan_groups_lock:
        path = scan_groups_path()
        groups = _read_scan_groups(path)
        if name not in groups and len(groups) >= SCAN_GROUPS_MAX:
            raise ValueError(f'at most {SCAN_GROUPS_MAX} groups')
        groups[name] = robots
        _write_scan_groups(path, groups)
        return groups


def delete_scan_group(name) -> Optional[Dict[str, List[str]]]:
    """Delete a group; returns remaining groups, or None if it didn't exist."""
    name = name.strip() if isinstance(name, str) else ''
    with _scan_groups_lock:
        path = scan_groups_path()
        groups = _read_scan_groups(path)
        if name not in groups:
            return None
        del groups[name]
        _write_scan_groups(path, groups)
        return groups


class TcpRelay:
    """
    A blind TCP relay: listens on a coordinator-side port and forwards every
    connection to a single remote (worker host, port). Remote Sphero WebSocket
    servers run on the worker Pi, but browsers only ever reach the coordinator;
    this relay bridges the gap so the CONSOLE link works through one host.

    Bytes are forwarded verbatim in both directions, so HTTP and the WebSocket
    upgrade both pass through unchanged. One accept thread plus two pump threads
    per connection; daemon threads, so they never block process exit.
    """

    def __init__(self, listen_port: int, target_host: str, target_port: int):
        self.listen_port = listen_port
        self.target_host = target_host
        self.target_port = target_port
        self._server: Optional[socket.socket] = None
        self._accept_thread: Optional[threading.Thread] = None
        self._running = False

    def start(self):
        """Bind, listen, and spawn the accept loop. Raises on bind failure."""
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('0.0.0.0', self.listen_port))
        server.listen(16)
        self._server = server
        self._running = True
        self._accept_thread = threading.Thread(
            target=self._accept_loop, daemon=True,
        )
        self._accept_thread.start()

    def _accept_loop(self):
        while self._running:
            try:
                client, _ = self._server.accept()
            except OSError:
                break  # listen socket closed by stop()
            threading.Thread(
                target=self._handle, args=(client,), daemon=True,
            ).start()

    def _handle(self, client: socket.socket):
        try:
            upstream = socket.create_connection(
                (self.target_host, self.target_port), timeout=5,
            )
        except OSError:
            client.close()
            return
        threading.Thread(
            target=self._pump, args=(client, upstream), daemon=True,
        ).start()
        self._pump(upstream, client)

    @staticmethod
    def _pump(src: socket.socket, dst: socket.socket):
        try:
            while True:
                data = src.recv(65536)
                if not data:
                    break
                dst.sendall(data)
        except OSError:
            pass
        finally:
            for sock in (src, dst):
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    sock.close()
                except OSError:
                    pass

    def stop(self):
        """Stop accepting and close the listen socket. Idempotent."""
        if not self._running:
            return
        self._running = False
        if self._server is not None:
            try:
                self._server.close()
            except OSError:
                pass
            self._server = None


def fleet_robot_status(entry: Dict, now: float) -> str:
    """FleetRobot.status from a FleetNode roster entry: the link-state and
    heartbeat-freshness part of SpheroInstanceManager._instance_status (no
    process/agent checks -- FleetNode has neither)."""
    link_state = entry.get('link_state')
    if link_state in LINK_DOWN_STATES:
        return link_state
    if (link_state in PRE_CONNECT_STATES
            and (now - entry.get('link_state_at', 0.0)) <= HEARTBEAT_FRESH_SEC):
        return 'connecting'
    last_seen = entry.get('last_seen', 0.0)
    if last_seen > 0.0 and (now - last_seen) <= HEARTBEAT_FRESH_SEC:
        return 'running'
    if (now - entry.get('added_at', now)) <= INSTANCE_CONNECT_WINDOW:
        return 'connecting'
    return 'failed'


class FleetNode(Node):
    """Publishes /sphero_fleet/robots with per-Sphero telemetry."""

    def __init__(self):
        super().__init__('sphero_fleet_node')
        latched = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.publisher = self.create_publisher(FleetState, '/sphero_fleet/robots', latched)
        # Fleet-wide BLE hold release (batched deploy). Reliable +
        # transient_local depth 1, so a controller that subscribes late still
        # gets the last release. seq starts at wall-clock ms so it keeps
        # increasing across webserver restarts (the latched message from a
        # previous run must never look newer).
        self.release_pub = self.create_publisher(
            String, FLEET_RELEASE_TOPIC, latched)
        self._release_lock = threading.Lock()
        self._release_seq = int(time.time() * 1000)
        # QoS for /localization position subscriptions: depth-10 VOLATILE to
        # match the position publishers' default PoseStamped profile.
        self._loc_qos = QoSProfile(
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        # robots[name] = {'name_safe', 'added_at', 'last_seen',
        #                 'battery', 'x', 'y', 'heading',
        #                 'link_state', 'link_state_at', 'link_down_at',
        #                 'worker', 'pos_sub', 'status_sub', 'error_sub'}
        # link_state = last explicit /status connection_state ('connected',
        # 'reconnecting', 'disconnected'), or None for a device controller that
        # never sent one (legacy -> pure heartbeat freshness). link_state_at is
        # refreshed by every /status (reconnecting repeats ~1 Hz), so the time
        # the link first went down is kept separately in link_down_at for the
        # transition log. worker = remote worker name, None when local.
        # link_state may also be a PRE_CONNECT_STATES value. holding = the
        # controller's BLE quiet gate is holding (from /status); spawn_id =
        # the controller's per-spawn id (from /status), None until seen.
        # startup_complete = the controller finished its post-release BLE
        # setup (from /status; False when the field is missing).
        self.robots: Dict[str, Dict] = {}
        self._lock = threading.Lock()
        self.timer = self.create_timer(1.0, self._publish_fleet_state)

    def add_robot(self, name: str, name_safe: str,
                  worker: Optional[str] = None):
        with self._lock:
            if name in self.robots:
                return
            # Shared localization position contract: subscribe by name_safe.
            # Receives pose from the active localization publisher (the overhead
            # Kinect) — source-agnostic.
            pos_sub = self.create_subscription(
                PoseStamped,
                f'/localization/{name_safe}/position',
                lambda msg, n=name: self._on_localization(n, msg),
                self._loc_qos,
            )
            # Heartbeat: the device controller publishes a /status JSON on a
            # timer while the BLE link is live, and immediately on every link
            # transition (connection_state). Works for remote instances too
            # (topic crosses the graph).
            status_sub = self.create_subscription(
                String,
                f'/sphero/{name_safe}/status',
                lambda msg, n=name: self._on_status(n, msg),
                10,
            )
            # Terminal BLE loss: {"error": "ble_lost"} just before the device
            # process exits. Backstop in case the final 'disconnected' status
            # is lost while the process goes down.
            error_sub = self.create_subscription(
                String,
                f'/sphero/{name_safe}/device_error',
                lambda msg, n=name: self._on_device_error(n, msg),
                10,
            )
            self.robots[name] = {
                'name_safe': name_safe,
                'added_at': time.time(),
                'last_seen': 0.0,
                'battery': None,  # None until a heartbeat carries one
                'x': 0.0,
                'y': 0.0,
                'heading': 0,
                'link_state': None,
                'link_state_at': 0.0,
                'link_down_at': 0.0,
                'ble_lost_logged': False,
                'holding': False,
                'startup_complete': False,
                'spawn_id': None,
                'worker': worker,
                'pos_sub': pos_sub,
                'status_sub': status_sub,
                'error_sub': error_sub,
            }
        self._publish_fleet_state()

    def remove_robot(self, name: str):
        with self._lock:
            entry = self.robots.pop(name, None)
        if entry is not None:
            if entry.get('pos_sub') is not None:
                self.destroy_subscription(entry['pos_sub'])
            if entry.get('status_sub') is not None:
                self.destroy_subscription(entry['status_sub'])
            if entry.get('error_sub') is not None:
                self.destroy_subscription(entry['error_sub'])
            self._publish_fleet_state()

    # Dead code: no callers, and FleetRobot.status is now derived by
    # fleet_robot_status(), so a value set here is never published.
    def set_robot_status(self, name: str, status: str):
        with self._lock:
            if name in self.robots:
                self.robots[name]['status'] = status

    def _entry(self, name: str):
        """Roster entry for `name`, or None with a warning.

        The miss used to be silent, and its only symptom was last_seen frozen at
        0.0 while the dashboard read 'connecting' then 'failed' -- indistinguish-
        able from a robot that is simply not sending telemetry. Say which.
        """
        entry = self.robots.get(name)
        if entry is None:
            self.get_logger().warning(
                f'telemetry for unknown robot {name!r} (roster: '
                f'{sorted(self.robots)})', throttle_duration_sec=10.0)
        return entry

    def _on_status(self, name: str, msg: String):
        """A /status message arrived; track its connection_state.

        'connected' (or a legacy heartbeat without a recognised state) refreshes
        last_seen and battery (battery.percentage). 'reconnecting'/'disconnected'
        mark the link down at once and zero last_seen so freshness can't read
        'running'; battery in those messages is a stale cached value, so it is
        not read.

        'initializing'/'connecting' (PRE_CONNECT_STATES) set link_state only:
        the process is alive but the link is not up, so last_seen is left
        alone. `holding` (quiet gate) and `spawn_id` are stored from any
        /status that carries them.
        """
        try:
            payload = json.loads(msg.data)
            state = payload.get('connection_state')
        except (ValueError, AttributeError):
            payload = None
            state = None
        log = None
        pre_log = None
        with self._lock:
            entry = self._entry(name)
            if entry is None:
                return
            now = time.time()
            prev = entry.get('link_state')
            if isinstance(payload, dict):
                entry['holding'] = bool(payload.get('holding', False))
                entry['startup_complete'] = bool(
                    payload.get('startup_complete', False))
                spawn_id = payload.get('spawn_id')
                new_spawn = (spawn_id is not None
                             and spawn_id != entry.get('spawn_id'))
                if spawn_id is not None:
                    entry['spawn_id'] = spawn_id
            else:
                new_spawn = False
            if state in PRE_CONNECT_STATES:
                # First sight of each stage per spawn; the ~1 Hz repeats are
                # silent.
                if state != prev or new_spawn:
                    pre_log = (state, entry.get('worker'))
                entry['link_state'] = state
                entry['link_state_at'] = now
            elif state in LINK_DOWN_STATES:
                if state != prev:
                    if prev not in LINK_DOWN_STATES:
                        entry['link_down_at'] = now
                    log = ('warning', state, None, entry.get('worker'))
                entry['link_state'] = state
                entry['link_state_at'] = now
                entry['last_seen'] = 0.0
            else:
                if state == 'connected':
                    if prev != 'connected':
                        down_for = (now - entry.get('link_down_at', 0.0)
                                    if prev in LINK_DOWN_STATES else None)
                        log = ('info', state, down_for, entry.get('worker'))
                        entry['ble_lost_logged'] = False
                    entry['link_state'] = 'connected'
                    entry['link_state_at'] = now
                entry['last_seen'] = now
                battery = (payload.get('battery')
                           if isinstance(payload, dict) else None)
                if isinstance(battery, dict) and 'percentage' in battery:
                    entry['battery'] = int(battery['percentage'])
        if pre_log is not None:
            state, worker = pre_log
            text = f'{name} link {state}'
            if worker:
                text += f' [worker {worker}]'
            # Own call site (info only); see the severity note below.
            self.get_logger().info(text)
        # Transitions only (never per heartbeat); formatted outside the lock.
        if log is not None:
            level, state, down_for, worker = log
            text = f'{name} link {state}'
            if down_for is not None:
                text += f' (was down {down_for:.1f}s)'
            if worker:
                text += f' [worker {worker}]'
            # One call site per severity: rclpy raises if a single call site
            # logs at different severities ('Logger severity cannot be
            # changed between calls'), which killed the executor thread.
            if level == 'warning':
                self.get_logger().warning(text)
            else:
                self.get_logger().info(text)

    def _on_device_error(self, name: str, msg: String):
        """A ble_lost device_error is terminal: treat it as 'disconnected'."""
        try:
            payload = json.loads(msg.data)
            error = payload.get('error')
        except (ValueError, AttributeError):
            return
        if error != 'ble_lost':
            return
        worker = None
        with self._lock:
            entry = self._entry(name)
            if entry is None:
                return
            now = time.time()
            if entry.get('link_state') not in LINK_DOWN_STATES:
                entry['link_down_at'] = now
            entry['link_state'] = 'disconnected'
            entry['link_state_at'] = now
            entry['last_seen'] = 0.0
            # The controller bursts ~10 ble_lost (interleaved with
            # 'disconnected' /status), so log once per down episode; a later
            # 'connected' re-arms it.
            first = not entry.get('ble_lost_logged', False)
            entry['ble_lost_logged'] = True
            worker = entry.get('worker')
        if first:
            text = (f'{name} link lost: controller exited '
                    f'(ble_lost: {payload.get("message", "")})')
            if worker:
                text += f' [worker {worker}]'
            self.get_logger().error(text)

    def _on_localization(self, name: str, msg: PoseStamped):
        # Active positioning source publishes in cm; convert to meters once.
        # Orientation = the tracker's EKF yaw in the field frame (CCW from
        # field +x). heading = that yaw in integer degrees, (-180, 180]; an
        # identity/zero orientation (no heading fix yet) keeps the last one.
        q = msg.pose.orientation
        yaw = quat_to_yaw_deg(float(q.x), float(q.y), float(q.z), float(q.w))
        with self._lock:
            entry = self.robots.get(name)
            if entry is None:
                return
            entry['x'] = float(msg.pose.position.x) / 100.0
            entry['y'] = float(msg.pose.position.y) / 100.0
            if yaw is not None:
                entry['heading'] = int(round(yaw))

    def publish_ble_release(self, spawn_ids: List[str], reason: str) -> int:
        """Publish one /fleet/ble_release. Controllers holding with
        fleet_hold release when their spawn_id is listed ('*' = all)."""
        with self._release_lock:
            self._release_seq += 1
            seq = self._release_seq
            payload = {'seq': seq, 'stamp': time.time(),
                       'spawn_ids': list(spawn_ids), 'reason': reason}
            self.release_pub.publish(String(data=json.dumps(payload)))
        # Own info call site (see the severity note in _on_status).
        self.get_logger().info(
            f'fleet BLE release seq={seq} reason={reason} '
            f'spawn_ids={list(spawn_ids)}')
        return seq

    def _publish_fleet_state(self):
        msg = FleetState()
        msg.header.stamp = self.get_clock().now().to_msg()
        now = time.time()
        with self._lock:
            for name, entry in self.robots.items():
                robot = FleetRobot()
                robot.name = name
                robot.name_safe = entry['name_safe']
                robot.status = fleet_robot_status(entry, now)
                robot.battery_percentage = entry['battery'] or 0
                robot.pose = Point(x=entry['x'], y=entry['y'], z=0.0)
                robot.heading = entry['heading']
                robot.added_at = entry['added_at']
                robot.last_seen = entry['last_seen']
                msg.robots.append(robot)
        self.publisher.publish(msg)


class SpheroInstanceManager:
    """Manages multiple Sphero instances and their WebSocket servers."""

    def __init__(self, fleet_node: Optional[FleetNode] = None):
        """Initialize the instance manager."""
        self.fleet_node = fleet_node
        self.instances: Dict[str, Dict] = {}
        # Format: {
        #     'SB-3660': {
        #         'name': 'SB-3660',
        #         'port': 5001,
        #         'process': subprocess.Popen,
        #         'status': 'running'|'stopped',
        #         'added_at': timestamp
        #     }
        # }
        self.next_port = 5001  # Starting port for WebSocket servers
        # External localization (set_external_location on spawned instances) is
        # on by default: the overhead Kinect (kinect_field_tracking, launched
        # outside the webserver) publishes /localization/<name>/position for all
        # units. Override with EXTERNAL_LOCALIZATION=0/false to disable.
        self.external_localization_enabled = (
            os.environ.get('EXTERNAL_LOCALIZATION', 'true').lower()
            not in ('0', 'false', 'no')
        )

        # Worker registry for distributed BLE workers (Phase 2). Loaded from
        # config/workers.yaml; provides least-loaded selection + capacity
        # accounting. Selection/accounting only for now -- add_sphero still
        # spawns locally (remote wiring is Phase 3). None if no config present,
        # which keeps the current single-host flow working unchanged.
        self.worker_registry = self._load_worker_registry()
        # Per-worker cached agent /status: name -> {'ts', 'online', 'data'}.
        # Populated lazily by _agent_status_cached(); TTL AGENT_STATUS_TTL.
        self._agent_status_cache: Dict[str, Dict] = {}
        # Per-local-instance cached /api/status: name -> {'ts', 'data'}.
        # Populated lazily by _instance_health_cached(); TTL INSTANCE_HEALTH_TTL.
        self._instance_health_cache: Dict[str, Dict] = {}
        # Batched deploy jobs (one running at a time). job_id -> DeployJob,
        # newest last; only the last few are kept.
        self._deploy_lock = threading.Lock()
        self._deploy_jobs: Dict[str, DeployJob] = {}
        # Scan battery sweep (one at a time) + per-robot reading cache.
        self._battery_lock = threading.Lock()
        self._battery_cache = BatteryCache()
        self._battery_sweep: Optional[BatterySweep] = None

    def _load_worker_registry(self) -> Optional[WorkerRegistry]:
        """Load config/workers.yaml into a WorkerRegistry, or None if absent."""
        try:
            share = get_package_share_directory('multirobot_webserver')
            path = os.path.join(share, 'config', 'workers.yaml')
            if not os.path.exists(path):
                return None
            registry = WorkerRegistry.from_yaml(path)
            print(f'Loaded worker registry: '
                  f'{[w.name for w in registry.all()]}')
            return registry
        except Exception as exc:  # noqa: BLE001 - registry is optional in Ph2
            print(f'Worker registry not loaded: {exc}')
            return None

    # --- Worker launcher-agent HTTP client -----------------------------------

    def _agent_headers(self) -> Dict[str, str]:
        """Auth header for agent calls. Empty when no token (dev mode)."""
        token = self.worker_registry.agent_token if self.worker_registry else ''
        return {'Authorization': f'Bearer {token}'} if token else {}

    def _agent_spawn(self, worker, sphero_name: str, port: int,
                     external_localization: bool,
                     fleet_hold: bool = False) -> Dict:
        """
        POST {base}/spawn on `worker`. The caller allocates the port; the agent
        does not. fleet_hold=True (batched deploy only) adds
        "fleet_hold": true, which the agent passes on as
        SPHERO_BLE_FLEET_HOLD=1: the controller holds after connecting until
        a /fleet/ble_release names its spawn_id. Returns the agent's JSON
        payload on a 2xx response. Raises RuntimeError on timeout, transport error, non-2xx, or a non-success
        payload so the caller can roll back cleanly.
        """
        url = f'{worker.base_url}/spawn'
        body = {
            'name': sphero_name,
            'port': port,
            'external_localization': external_localization,
        }
        if fleet_hold:
            body['fleet_hold'] = True
        try:
            resp = requests.post(
                url,
                json=body,
                headers=self._agent_headers(),
                timeout=AGENT_TIMEOUT,
            )
        except requests.RequestException as exc:
            raise RuntimeError(f'agent {worker.name} unreachable: {exc}')
        if resp.status_code // 100 != 2:
            raise RuntimeError(
                f'agent {worker.name} spawn failed (HTTP {resp.status_code})'
            )
        try:
            payload = resp.json()
        except ValueError:
            raise RuntimeError(f'agent {worker.name} returned non-JSON spawn')
        if not payload.get('success', True):
            raise RuntimeError(
                payload.get('message', f'agent {worker.name} spawn rejected')
            )
        return payload

    def _agent_remove(self, worker, sphero_name: str) -> bool:
        """
        DELETE {base}/spawn/<name> on `worker`. Best-effort: returns True on a
        2xx (or 404, already-gone) response, False if the agent is unreachable
        or errors. Never raises — remote teardown must not block local cleanup.
        """
        url = f'{worker.base_url}/spawn/{sphero_name}'
        try:
            resp = requests.delete(
                url, headers=self._agent_headers(), timeout=AGENT_TIMEOUT,
            )
        except requests.RequestException as exc:
            print(f"   ⚠️  agent {worker.name} unreachable on remove: {exc}")
            return False
        if resp.status_code == 404 or resp.status_code // 100 == 2:
            return True
        print(f"   ⚠️  agent {worker.name} remove HTTP {resp.status_code}")
        return False

    def _agent_status_cached(self, worker) -> Optional[Dict]:
        """
        Cached GET {base}/status for `worker` (TTL AGENT_STATUS_TTL). Returns
        the agent's JSON dict, or None if currently unreachable. Updates the
        registry's online flag as a side effect. Never raises.
        """
        now = time.time()
        cached = self._agent_status_cache.get(worker.name)
        if cached is not None and (now - cached['ts']) < AGENT_STATUS_TTL:
            return cached['data']
        data: Optional[Dict] = None
        online = False
        try:
            resp = requests.get(
                f'{worker.base_url}/status',
                headers=self._agent_headers(),
                timeout=AGENT_TIMEOUT,
            )
            if resp.status_code // 100 == 2:
                data = resp.json()
                online = True
        except (requests.RequestException, ValueError):
            data = None
            online = False
        self._agent_status_cache[worker.name] = {'ts': now, 'data': data}
        if self.worker_registry is not None:
            self.worker_registry.set_online(worker.name, online)
        return data

    def _instance_health_cached(self, instance: Dict) -> Optional[Dict]:
        """
        Cached GET {instance.url}/api/status for a LOCAL instance (TTL
        INSTANCE_HEALTH_TTL). Returns the instance's status dict (with
        'controller_ready' and 'connected' BLE telemetry), or None if the
        instance isn't answering yet / is unreachable. Mirrors the
        _agent_status_cached TTL+caching pattern so a slow instance can't stall
        the /spheros listing. Never raises.
        """
        name = instance['name']
        now = time.time()
        cached = self._instance_health_cache.get(name)
        if cached is not None and (now - cached['ts']) < INSTANCE_HEALTH_TTL:
            return cached['data']
        data: Optional[Dict] = None
        try:
            resp = requests.get(
                f"{instance['url']}/api/status",
                timeout=INSTANCE_HEALTH_TIMEOUT,
            )
            if resp.status_code // 100 == 2:
                data = resp.json()
        except (requests.RequestException, ValueError):
            data = None
        self._instance_health_cache[name] = {'ts': now, 'data': data}
        return data

    def add_sphero(self, sphero_name: str) -> Dict:
        """
        Add a new Sphero instance and launch its WebSocket server.

        Args:
            sphero_name: Name of the Sphero (e.g., 'SB-3660')

        Returns:
            Dictionary with instance information
        """
        if sphero_name in self.instances:
            existing = self.instances[sphero_name]
            return {
                'success': False,
                'message': f'Sphero {sphero_name} already exists',
                'instance': {k: v for k, v in existing.items()
                             if k not in ('process', 'relay')}
            }

        # Distributed path: when a worker registry is loaded, spawn on the
        # least-loaded remote worker instead of locally. Falls through to the
        # local subprocess path below when no registry is present.
        if self.worker_registry is not None:
            return self._add_sphero_remote(sphero_name)

        try:
            # Assign port
            port = self.next_port
            self.next_port += 1

            # Launch WebSocket server for this instance
            print(f"➕ Adding {sphero_name} on port {port}...")
            # Inherit stdout/stderr to see debug logs from WebSocket server and controllers
            cmd = [
                'ros2', 'run', 'sphero_instance_controller',
                'sphero_instance_websocket_server.py',
                sphero_name,
                str(port)
            ]

            # Enable external_localization by default: the overhead Kinect
            # publishes /localization/<name>/position for all units. Overridable
            # via the EXTERNAL_LOCALIZATION env flag.
            if self.external_localization_enabled:
                cmd.append('true')
                print(f"   External localization enabled for {sphero_name}")

            process = subprocess.Popen(cmd)

            # Store instance info
            instance_info = {
                'name': sphero_name,
                'port': port,
                'process': process,
                'status': 'starting',
                'added_at': time.time(),
                'url': f'http://localhost:{port}'
            }

            self.instances[sphero_name] = instance_info

            # Wait a bit for server to start
            time.sleep(2)

            # Check if process is still running. The shell being alive only
            # means the websocket server launched -- the BLE link comes later,
            # so seed 'connecting'. _instance_status() promotes to 'running'
            # once /api/status reports a live BLE connection.
            if process.poll() is None:
                instance_info['status'] = 'connecting'
                print(f"✓ {sphero_name} added successfully on port {port}")
                if self.fleet_node is not None:
                    self.fleet_node.add_robot(
                        sphero_name, sphero_name.replace('-', '_'))
                return {
                    'success': True,
                    'message': f'Sphero {sphero_name} added successfully',
                    'instance': {k: v for k, v in instance_info.items()
                                 if k not in ('process', 'relay')}
                }
            else:
                # Process died
                del self.instances[sphero_name]
                print(f"✗ Failed to start {sphero_name} - process died")
                return {
                    'success': False,
                    'message': f'Failed to start WebSocket server for {sphero_name}',
                    'instance': None
                }

        except Exception as e:
            print(f"✗ Error adding {sphero_name}: {e}")
            return {
                'success': False,
                'message': f'Error: {str(e)}',
                'instance': None
            }

    def _add_sphero_remote(self, sphero_name: str,
                           worker_name: Optional[str] = None,
                           fleet_hold: bool = False) -> Dict:
        """
        Spawn `sphero_name` on the least-loaded remote worker via its launcher
        agent, or on `worker_name` when given (batched deploy). Capacity is
        accounted only after a confirmed spawn; any failure rolls back fully
        (no registry assignment, no instance entry, no fleet robot) and
        returns a failure dict.
        """
        # A deploy owns the radios: stop the scan battery sweep (the read in
        # flight finishes under the worker's BLE lock first).
        self.cancel_battery_sweep()
        if worker_name is not None:
            worker = self.worker_registry.get(worker_name)
            if worker is None or not worker.online or worker.free <= 0:
                return {'success': False, 'instance': None,
                        'message': f'worker {worker_name} unavailable'}
        else:
            try:
                worker = self.worker_registry.select_worker()
            except RuntimeError as exc:
                return {'success': False, 'message': str(exc),
                        'instance': None}

        # Coordinator allocates the port (the agent does not). Like the local
        # flow, this is a monotonic global counter that is NOT reclaimed on
        # failure — consistent and intentional.
        port = self.next_port
        self.next_port += 1

        print(f"➕ Adding {sphero_name} on worker {worker.name} "
              f"({worker.base_url}) port {port}...")
        try:
            payload = self._agent_spawn(
                worker, sphero_name, port,
                external_localization=self.external_localization_enabled,
                fleet_hold=fleet_hold,
            )
        except RuntimeError as exc:
            print(f"✗ Remote spawn of {sphero_name} on {worker.name} failed: {exc}")
            return {'success': False, 'message': str(exc), 'instance': None}

        # Spawn confirmed — account capacity now. From here on, any failure must
        # release this assignment as part of rollback.
        self.worker_registry.assign(worker)
        relay: Optional[TcpRelay] = None
        try:
            # Coordinator is the source of truth for the port (the agent echoes
            # it back, but we use the locally-allocated value). The remote
            # WebSocket server runs on the worker; we stand up a coordinator-side
            # relay on the same port that forwards to worker.host:port so the
            # browser only ever talks to the coordinator. CONSOLE links are then
            # served through this host (the front-end rewrites url's host).
            relay = TcpRelay(port, worker.host, port)
            relay.start()
            url = f'http://{worker.host}:{port}'
            if self.fleet_node is not None:
                self.fleet_node.add_robot(
                    sphero_name, sphero_name.replace('-', '_'),
                    worker=worker.name)
            instance_info = {
                'name': sphero_name,
                'port': port,
                'process': None,          # remote: no local subprocess
                'relay': relay,           # coordinator-side TCP relay
                'status': 'running',
                'added_at': time.time(),
                'url': url,
                'worker': worker.name,
                'host': worker.host,
            }
            self.instances[sphero_name] = instance_info
        except Exception as exc:  # noqa: BLE001 - roll back the remote spawn
            print(f"✗ Bookkeeping failed for {sphero_name}; rolling back: {exc}")
            if relay is not None:
                relay.stop()
            self._agent_remove(worker, sphero_name)
            self.worker_registry.release(worker.name)
            self.instances.pop(sphero_name, None)
            return {'success': False, 'message': f'Error: {exc}', 'instance': None}

        print(f"✓ {sphero_name} added on {worker.name} at {url}")
        return {
            'success': True,
            'message': f'Sphero {sphero_name} added on worker {worker.name}',
            'instance': {k: v for k, v in instance_info.items()
                         if k not in ('process', 'relay')},
        }

    def remove_sphero(self, sphero_name: str) -> Dict:
        """
        Remove a Sphero instance and stop its WebSocket server.

        Args:
            sphero_name: Name of the Sphero

        Returns:
            Dictionary with result
        """
        if sphero_name not in self.instances:
            return {
                'success': False,
                'message': f'Sphero {sphero_name} not found'
            }

        try:
            instance = self.instances[sphero_name]
            worker_name = instance.get('worker')

            if worker_name is not None:
                # Remote instance: ask its worker agent to tear it down. Agent
                # unreachable is non-fatal — we still drop local bookkeeping so
                # the slot is reclaimed.
                print(f"➖ Removing {sphero_name} from worker {worker_name}...")
                worker = (self.worker_registry.get(worker_name)
                          if self.worker_registry is not None else None)
                if worker is not None:
                    ok = self._agent_remove(worker, sphero_name)
                    if not ok:
                        print(f"   ⚠️  {sphero_name} agent remove not confirmed; "
                              f"dropping local bookkeeping anyway")
                    self.worker_registry.release(worker_name)
                # Tear down the coordinator-side relay for this remote instance.
                relay = instance.get('relay')
                if relay is not None:
                    relay.stop()
            else:
                # Local instance: terminate the WebSocket server subprocess.
                process = instance['process']
                print(f"➖ Removing {sphero_name}...")
                process.terminate()
                try:
                    # Give it more time (10 seconds) to cleanly shut down all controllers
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    print(f"   ⚠️  Timeout - forcing shutdown of {sphero_name}")
                    process.kill()
                    process.wait()

            # Remove from instances
            del self.instances[sphero_name]
            if self.fleet_node is not None:
                self.fleet_node.remove_robot(sphero_name)

            print(f"✓ {sphero_name} removed")
            return {
                'success': True,
                'message': f'Sphero {sphero_name} removed successfully'
            }

        except Exception as e:
            print(f"✗ Error removing {sphero_name}: {e}")
            return {
                'success': False,
                'message': f'Error: {str(e)}'
            }

    def add_spheros_batch(self, names: List[str]) -> Dict:
        """
        Deploy several Spheros in one call by callsign. Per-item results carry
        the assigned port on success or a failure reason.

        Args:
            names: Raw callsigns; normalized here (strip, drop blanks, dedupe
                preserving first-seen order).

        Returns: {success, deployed, failed, results:[{name, success,
                  port?, reason?}]}
        """
        seen = set()
        ordered: List[str] = []
        for raw in names:
            name = str(raw).strip()
            if not name or name in seen:
                continue
            seen.add(name)
            ordered.append(name)

        results: List[Dict] = []
        deployed = 0
        for name in ordered:
            if name in self.instances:
                results.append({'name': name, 'success': False,
                                'reason': f'{name} already deployed'})
                continue
            res = self.add_sphero(name)
            if res.get('success'):
                deployed += 1
                inst = res.get('instance') or {}
                results.append({
                    'name': name,
                    'success': True,
                    'port': inst.get('port'),
                })
            else:
                results.append({'name': name, 'success': False,
                                'reason': res.get('message', 'deploy failed')})

        return {
            'success': True,
            'deployed': deployed,
            'failed': len(results) - deployed,
            'results': results,
        }

    # --- Batched deploy (one robot per worker per batch) --------------------

    @staticmethod
    def _dedupe(names: List[str]) -> List[str]:
        seen = set()
        out: List[str] = []
        for raw in names:
            name = str(raw).strip()
            if name and name not in seen:
                seen.add(name)
                out.append(name)
        return out

    def _deploy_workers(self) -> List:
        """Online workers with a free slot, in config order (refreshes the
        online flags through the cached agent /status)."""
        if self.worker_registry is None:
            return []
        out = []
        for worker in self.worker_registry.all():
            self._agent_status_cached(worker)
            if worker.online and worker.free > 0:
                out.append(worker)
        return out

    def should_batch_deploy(self, names: List[str]) -> bool:
        """Batch only with >1 new robot and >1 usable worker; otherwise the
        immediate add_spheros_batch path is used, as before."""
        new = [n for n in self._dedupe(names) if n not in self.instances]
        if len(new) < 2 or self.worker_registry is None:
            return False
        return len(self._deploy_workers()) > 1

    def active_deploy_job(self) -> Optional[DeployJob]:
        with self._deploy_lock:
            for job in self._deploy_jobs.values():
                if job.running:
                    return job
        return None

    def get_deploy_job(self, job_id: Optional[str] = None
                       ) -> Optional[DeployJob]:
        """Job by id, or the newest job when job_id is None."""
        with self._deploy_lock:
            if job_id is None:
                return (list(self._deploy_jobs.values())[-1]
                        if self._deploy_jobs else None)
            return self._deploy_jobs.get(job_id)

    def start_deploy_job(self, names: List[str], run: bool = True
                         ) -> DeployJob:
        """Plan and start a batched deploy on a background thread.

        Raises DeployBusy if a job is already running.
        """
        with self._deploy_lock:
            for job in self._deploy_jobs.values():
                if job.running:
                    raise DeployBusy(job.job_id)
            ordered = self._dedupe(names)
            skipped = [n for n in ordered if n in self.instances]
            todo = [n for n in ordered if n not in self.instances]
            workers = [(w.name, w.free) for w in self._deploy_workers()]
            batches, unassigned = plan_batches(todo, workers)
            job = DeployJob(
                uuid.uuid4().hex[:8], batches,
                spawn=self._deploy_spawn,
                robot_states=self._deploy_robot_states,
                release=self.publish_ble_release,
                unassigned=unassigned, skipped=skipped)
            self._deploy_jobs[job.job_id] = job
            while len(self._deploy_jobs) > DEPLOY_JOBS_KEPT:
                del self._deploy_jobs[next(iter(self._deploy_jobs))]
        print(f'[deploy] job {job.job_id}: {len(todo)} robot(s) in '
              f'{len(batches)} batch(es) over {len(workers)} worker(s)'
              + (f'; no slot for {", ".join(unassigned)}' if unassigned else ''))
        if run:
            job.start()
        return job

    def _deploy_spawn(self, name: str, worker_name: str) -> Dict:
        if name in self.instances:
            return {'success': False, 'message': f'{name} already deployed'}
        return self._add_sphero_remote(name, worker_name=worker_name,
                                       fleet_hold=True)

    def _deploy_robot_states(self) -> Dict[str, Dict]:
        robots = self.fleet_node.robots if self.fleet_node is not None else {}
        return {i['name']: {'status': i['status'], 'holding': i['holding'],
                            'stage': i['stage'], 'worker': i['worker'],
                            'startup_complete': i['startup_complete'],
                            'spawn_id': (robots.get(i['name']) or {})
                            .get('spawn_id')}
                for i in self.get_all_instances()}

    def publish_ble_release(self, spawn_ids: List[str],
                            reason: str) -> Optional[int]:
        """Publish a fleet BLE release; returns its seq, or None without a
        fleet node (nothing can be released then)."""
        if self.fleet_node is None:
            print(f'[deploy] no fleet node; cannot release {spawn_ids}')
            return None
        return self.fleet_node.publish_ble_release(spawn_ids, reason)

    def remove_spheros_batch(self, names: List[str]) -> Dict:
        """
        Detach several Spheros in one call. Thin loop over remove_sphero;
        per-item results mirror add_spheros_batch.

        Returns: {success, removed, failed, results:[{name, success, reason?}]}
        """
        results: List[Dict] = []
        removed = 0
        for raw in names:
            name = str(raw).strip()
            if not name:
                continue
            res = self.remove_sphero(name)
            if res.get('success'):
                removed += 1
                results.append({'name': name, 'success': True})
            else:
                results.append({'name': name, 'success': False,
                                'reason': res.get('message', 'detach failed')})

        return {
            'success': True,
            'removed': removed,
            'failed': len(results) - removed,
            'results': results,
        }

    def broadcast_task(self, task_core: dict,
                       start_offset: float) -> Dict:
        """
        Fan ONE task (or one concurrent bundle) to every running instance in
        parallel. `task_core` is the task body sans timing: either a single
        `{task_type, parameters}` or a bundle `{tasks:[...]}`. A single
        coordinator timestamp `now` is stamped ONCE before dispatch; the SAME
        payload (incl. `now` and `start_offset`) goes to every unit so
        NTP-synced controllers fire together at `now + start_offset`. Per-POST
        timeout keeps a dead unit from blocking the others.

        Returns: {success, sent, failed, now, start_offset, start_time,
                  results:[{name, success, error?}]}
        """
        # Snapshot running targets so a concurrent add/remove can't mutate the
        # instance dict mid-fan-out.
        targets = [(inst['name'], inst['url'])
                   for inst in self.instances.values()
                   if self._instance_status(inst) == 'running']
        if not targets:
            return {'success': False, 'message': 'No units deployed'}

        # Stamp the coordinator clock ONCE; every unit receives this same value.
        now = time.time()
        payload = {
            **task_core,
            'now': now,
            'start_offset': start_offset,
        }

        def _post_one(name: str, url: str) -> Dict:
            try:
                r = requests.post(f'{url}/api/task', json=payload,
                                  timeout=BROADCAST_POST_TIMEOUT)
                if 200 <= r.status_code < 300:
                    return {'name': name, 'success': True}
                return {'name': name, 'success': False,
                        'error': f'HTTP {r.status_code}'}
            except requests.RequestException as exc:
                return {'name': name, 'success': False, 'error': str(exc)}

        results: List[Dict] = []
        with ThreadPoolExecutor(
                max_workers=min(BROADCAST_MAX_WORKERS, len(targets))) as ex:
            futures = [ex.submit(_post_one, name, url) for name, url in targets]
            # No timeout on as_completed: the per-POST timeout bounds each worker,
            # so we always collect every result while they ran concurrently.
            for fut in as_completed(futures):
                results.append(fut.result())

        sent = sum(1 for r in results if r['success'])
        return {
            'success': True,
            'sent': sent,
            'failed': len(results) - sent,
            'now': now,
            'start_offset': start_offset,
            'start_time': now + start_offset,
            'results': results,
        }

    def _post_task_to_unit(self, name: str, url: str, payload: dict) -> Dict:
        """POST one task payload to a single unit's /api/task. Per-POST timeout
        keeps a dead unit from blocking the fan-out. Returns {name, success,
        error?}."""
        try:
            r = requests.post(f'{url}/api/task', json=payload,
                              timeout=BROADCAST_POST_TIMEOUT)
            if 200 <= r.status_code < 300:
                return {'name': name, 'success': True}
            return {'name': name, 'success': False,
                    'error': f'HTTP {r.status_code}'}
        except requests.RequestException as exc:
            return {'name': name, 'success': False, 'error': str(exc)}

    def dispatch_ir_formation(self, broadcasters: list) -> Dict:
        """
        Fan DIFFERENT robot-to-robot IR tasks to DIFFERENT running units.

        `broadcasters` is a list (max 4) of
        `{name, followers:[...], evaders:[...]}`. Each broadcaster i is assigned
        IR_CHANNEL_PAIRS[i] = (near, far) in payload order (server is the source
        of truth for channel assignment). The broadcaster gets `ir_broadcast`,
        its followers get `ir_follow`, its evaders get `ir_evade`, all carrying
        that broadcaster's (near, far). Each unit receives its OWN bare
        `{task_type, parameters}` (no now/start_offset — IR is a continuous
        toggle, not a synced one-shot).

        Validation is all-or-nothing: nothing is dispatched unless every entry
        passes. Returns {success, dispatched, failed, results:[{name, role,
        task_type, success, error?}]} or {success: False, message}.
        """
        if not isinstance(broadcasters, list) or not broadcasters:
            return {'success': False,
                    'message': 'broadcasters must be a non-empty list'}
        if len(broadcasters) > len(IR_CHANNEL_PAIRS):
            return {'success': False,
                    'message': f'max {len(IR_CHANNEL_PAIRS)} broadcasters'}

        # Snapshot running targets so a concurrent add/remove can't mutate the
        # instance dict mid-fan-out. Map name -> url for per-unit dispatch.
        running = {inst['name']: inst['url']
                   for inst in self.instances.values()
                   if self._instance_status(inst) == 'running'}
        if not running:
            return {'success': False, 'message': 'No units deployed'}

        # --- Validation pass (assign roles into a plan; dispatch nothing yet).
        # plan: name -> (role, task_type, near, far)
        plan: Dict[str, tuple] = {}
        seen_broadcasters = set()
        for entry in broadcasters:
            if not isinstance(entry, dict):
                return {'success': False,
                        'message': 'each broadcaster must be an object'}
            bname = entry.get('name')
            if not isinstance(bname, str) or not bname.strip():
                return {'success': False,
                        'message': 'broadcaster name must be a non-empty '
                                   'string'}
            bname = bname.strip()
            if bname in seen_broadcasters:
                return {'success': False,
                        'message': f'{bname} listed as broadcaster twice'}
            if bname not in running:
                return {'success': False,
                        'message': f'{bname} is not a running unit'}
            seen_broadcasters.add(bname)

        # Channel pairs assigned in payload order (matches client display order).
        for i, entry in enumerate(broadcasters):
            bname = entry['name'].strip()
            near, far = IR_CHANNEL_PAIRS[i]
            # A unit can't be both broadcaster and follower/evader.
            if bname in plan:
                return {'success': False,
                        'message': f'{bname} is assigned conflicting roles'}
            plan[bname] = ('broadcaster', 'ir_broadcast', near, far)

            followers = entry.get('followers', []) or []
            evaders = entry.get('evaders', []) or []
            if not isinstance(followers, list) or not isinstance(evaders, list):
                return {'success': False,
                        'message': 'followers and evaders must be lists'}

            for role, task_type, members in (
                    ('follower', 'ir_follow', followers),
                    ('evader', 'ir_evade', evaders)):
                for member in members:
                    if not isinstance(member, str) or not member.strip():
                        return {'success': False,
                                'message': f'{role} name must be a non-empty '
                                           'string'}
                    member = member.strip()
                    if member not in running:
                        return {'success': False,
                                'message': f'{member} is not a running unit'}
                    if member in seen_broadcasters:
                        return {'success': False,
                                'message': f'{member} is both a broadcaster '
                                           'and a follower/evader'}
                    if member in plan:
                        return {'success': False,
                                'message': f'{member} is assigned to more than '
                                           'one broadcaster/role'}
                    plan[member] = (role, task_type, near, far)

        # --- Dispatch: each unit gets its OWN payload (no shared now/offset).
        def _dispatch(name: str, role: str, task_type: str,
                      near: int, far: int) -> Dict:
            payload = {'task_type': task_type,
                       'parameters': {'near': near, 'far': far}}
            res = self._post_task_to_unit(name, running[name], payload)
            res['role'] = role
            res['task_type'] = task_type
            return res

        results: List[Dict] = []
        with ThreadPoolExecutor(
                max_workers=min(BROADCAST_MAX_WORKERS, len(plan))) as ex:
            futures = [ex.submit(_dispatch, name, role, task_type, near, far)
                       for name, (role, task_type, near, far) in plan.items()]
            for fut in as_completed(futures):
                results.append(fut.result())

        dispatched = sum(1 for r in results if r['success'])
        return {
            'success': True,
            'dispatched': dispatched,
            'failed': len(results) - dispatched,
            'results': results,
        }

    def stop_all_ir(self) -> Dict:
        """
        Clear all robot-to-robot IR behavior fleet-wide. Each running unit gets
        the three IR stop tasks (`ir_broadcast_stop`, `ir_follow_stop`,
        `ir_evade_stop`); a unit not running a given behavior treats its stop as
        a harmless no-op (per task contract). Units are stopped in parallel; the
        three stops per unit are sent sequentially. A unit is `success` only if
        all three stop POSTs returned 2xx, else it carries the first error.

        Returns {success, results:[{name, success, error?}]}.
        """
        targets = [(inst['name'], inst['url'])
                   for inst in self.instances.values()
                   if self._instance_status(inst) == 'running']
        if not targets:
            return {'success': True, 'results': []}

        stop_types = ('ir_broadcast_stop', 'ir_follow_stop', 'ir_evade_stop')

        def _stop_unit(name: str, url: str) -> Dict:
            for task_type in stop_types:
                res = self._post_task_to_unit(
                    name, url, {'task_type': task_type, 'parameters': {}})
                if not res['success']:
                    return {'name': name, 'success': False,
                            'error': res.get('error', 'stop failed')}
            return {'name': name, 'success': True}

        results: List[Dict] = []
        with ThreadPoolExecutor(
                max_workers=min(BROADCAST_MAX_WORKERS, len(targets))) as ex:
            futures = [ex.submit(_stop_unit, name, url)
                       for name, url in targets]
            for fut in as_completed(futures):
                results.append(fut.result())

        return {'success': True, 'results': results}

    def get_all_instances(self) -> List[Dict]:
        """
        Get information about all Sphero instances.

        Returns:
            List of instance dictionaries
        """
        result = []
        # list(): a deploy job thread may add instances concurrently.
        for name, instance in list(self.instances.items()):
            status = self._instance_status(instance)
            instance['status'] = status
            result.append({
                'name': instance['name'],
                'port': instance['port'],
                'status': status,
                'added_at': instance['added_at'],
                'url': instance['url'],
                'worker': instance.get('worker'),  # None for local instances
                **self._instance_detail(name, status),
            })

        return result

    def _instance_status(self, instance: Dict) -> str:
        """
        Liveness for one instance, derived from HEARTBEAT freshness.

        "Connected" truth = whether FleetNode received a
        /sphero/<name>/status heartbeat recently -- those only flow while the
        BLE link is live. This is uniform for local and
        remote (worker-agent) instances: a spawned-but-not-BLE-connected unit
        emits no heartbeat, so it never reads 'running'. The process/agent
        signals are used only to tell a still-coming-up unit
        ('connecting'/'unreachable'/'stopped') from a dead one ('failed').

        An explicit connection_state on /status overrides freshness at once:
        'disconnected' (reconnects exhausted; terminal, shown even after the
        process exits so local and remote read alike) and 'reconnecting'
        (while its ~1 Hz repeats stay fresh). A fresh pre-connect beacon
        ('initializing'/'connecting') reads 'connecting' with no time limit;
        the finer stage is reported separately by _instance_detail().
        """
        name = instance['name']
        worker_name = instance.get('worker')
        now = time.time()

        last_seen = 0.0
        added_at = instance.get('added_at', now)
        link_state = None
        link_state_at = 0.0
        if self.fleet_node is not None:
            entry = self.fleet_node.robots.get(name)
            if entry is not None:
                last_seen = entry.get('last_seen', 0.0)
                added_at = entry.get('added_at', added_at)
                link_state = entry.get('link_state')
                link_state_at = entry.get('link_state_at', 0.0)

        if link_state == 'disconnected':
            return 'disconnected'

        # Local: a dead subprocess is definitively failed (no BLE link possible).
        if worker_name is None and instance['process'].poll() is not None:
            return 'failed'

        if (link_state == 'reconnecting'
                and (now - link_state_at) <= HEARTBEAT_FRESH_SEC):
            return 'reconnecting'

        # A live pre-connect beacon (~1 Hz) proves the process is up and
        # waiting for / inside its BLE connect: 'connecting', even past
        # INSTANCE_CONNECT_WINDOW. Checked before freshness so a respawned
        # robot's old last_seen can't read 'running'.
        if (link_state in PRE_CONNECT_STATES
                and (now - link_state_at) <= HEARTBEAT_FRESH_SEC):
            return 'connecting'

        # Connection truth: heartbeat/telemetry freshness from FleetNode.
        if last_seen > 0.0 and (now - last_seen) <= HEARTBEAT_FRESH_SEC:
            return 'running'

        # No recent heartbeat -> not (yet) connected. Surface remote agent
        # problems if any.
        if worker_name is not None:
            worker = (self.worker_registry.get(worker_name)
                      if self.worker_registry is not None else None)
            if worker is None:
                return 'unknown'
            data = self._agent_status_cached(worker)
            if data is None:
                return 'unreachable'
            names = set()
            for item in (data.get('spheros') or []):
                names.add(item.get('name') if isinstance(item, dict) else item)
            if names and name not in names:
                return 'stopped'

        # Up at the process/agent level but no live BLE telemetry yet: still
        # connecting inside the grace window, otherwise the link is down.
        if (now - added_at) <= INSTANCE_CONNECT_WINDOW:
            return 'connecting'
        return 'failed'

    def _instance_detail(self, name: str, status: str) -> Dict:
        """UI extras next to status: pre-connect `stage`, quiet-gate
        `holding`, post-release `startup_complete` and `battery` (%). stage is
        'initializing'/'connecting' only while status is 'connecting' on a
        fresh pre-connect beacon, else None. battery is the last heartbeat
        value only while status is 'running', else None (not yet read)."""
        stage = None
        holding = False
        startup_complete = False
        battery = None
        entry = (self.fleet_node.robots.get(name)
                 if self.fleet_node is not None else None)
        if entry is not None:
            link_state = entry.get('link_state')
            if (status == 'connecting' and link_state in PRE_CONNECT_STATES
                    and (time.time() - entry.get('link_state_at', 0.0))
                    <= HEARTBEAT_FRESH_SEC):
                stage = link_state
            holding = bool(entry.get('holding', False))
            startup_complete = bool(entry.get('startup_complete', False))
            if status == 'running':
                battery = entry.get('battery')
        return {'stage': stage, 'holding': holding,
                'startup_complete': startup_complete, 'battery': battery}

    def workers_snapshot(self) -> Dict:
        """
        Snapshot of the worker registry for GET /api/workers. Refreshes each
        worker's online flag via cached agent /status, then reports per-worker
        state plus fleet totals. Empty (registry_loaded=False) with no config.
        """
        if self.worker_registry is None:
            return {'registry_loaded': False, 'workers': [],
                    'total_capacity': 0, 'total_count': 0}
        workers = []
        for worker in self.worker_registry.all():
            self._agent_status_cached(worker)  # refreshes online flag
            workers.append(worker.as_dict())
        return {
            'registry_loaded': True,
            'workers': workers,
            'total_capacity': self.worker_registry.total_capacity(),
            'total_count': self.worker_registry.total_count(),
        }

    def _agent_scan(self, worker, duration: float) -> Dict:
        """
        GET {base}/scan?duration=<s> on `worker`. Never raises. Results are
        keyed by the registry worker called, not the response's 'worker' field.
        Returns {'name', 'ok', 'busy', 'error', 'robots'}.
        """
        out = {'name': worker.name, 'ok': False, 'busy': False,
               'error': None, 'robots': []}
        try:
            resp = requests.get(
                f'{worker.base_url}/scan',
                params={'duration': duration},
                headers=self._agent_headers(),
                timeout=(SCAN_CONNECT_TIMEOUT,
                         2 * duration + SCAN_TIMEOUT_MARGIN),
            )
        except requests.RequestException as exc:
            out['error'] = f'unreachable: {exc.__class__.__name__}'
            return out
        try:
            payload = resp.json()
        except ValueError:
            payload = None
        if not isinstance(payload, dict):
            payload = {}
        if resp.status_code == 409:
            out['busy'] = True
            out['error'] = str(payload.get('error') or 'busy')
        elif resp.status_code // 100 != 2:
            out['error'] = str(payload.get('error')
                               or f'HTTP {resp.status_code}')
        elif not payload:
            out['error'] = 'bad response'
        else:
            robots = payload.get('robots')
            out['robots'] = robots if isinstance(robots, list) else []
            out['ok'] = True
        return out

    def _agent_battery(self, worker_name: str, name: str) -> Dict:
        """
        POST {base}/battery {name} on `worker_name`. Never raises. Returns the
        worker's reading fields, or {'battery_error': str} on any failure.
        """
        worker = (self.worker_registry.get(worker_name)
                  if self.worker_registry is not None else None)
        if worker is None:
            return {'battery_error': f'unknown worker {worker_name}'}
        try:
            resp = requests.post(f'{worker.base_url}/battery',
                                 json={'name': name},
                                 headers=self._agent_headers(),
                                 timeout=BATTERY_READ_TIMEOUT)
        except requests.RequestException as exc:
            return {'battery_error': f'unreachable: {exc.__class__.__name__}'}
        try:
            payload = resp.json()
        except ValueError:
            payload = None
        if not isinstance(payload, dict):
            payload = {}
        if resp.status_code // 100 != 2:
            return {'battery_error': str(payload.get('error')
                                         or f'HTTP {resp.status_code}')}
        return payload

    def start_battery_sweep(self, robots: List[Dict]) -> Optional[BatterySweep]:
        """
        Read the battery of every scanned robot whose cache entry is stale, on
        its best_worker. Returns the running sweep (an already running one is
        kept, never doubled), or the last sweep if nothing needs reading.
        """
        with self._battery_lock:
            sweep = self._battery_sweep
            if sweep is not None and sweep.running:
                return sweep
            todo = [(r['name'], r['best_worker']) for r in robots
                    if r.get('best_worker')
                    and not self._battery_cache.is_fresh(r['name'])]
            if not todo:
                return sweep
            sweep = BatterySweep(uuid.uuid4().hex[:8], todo,
                                 read=self._agent_battery,
                                 cache=self._battery_cache)
            self._battery_sweep = sweep
        print(f'[battery] sweep {sweep.sweep_id}: {len(todo)} robot(s)')
        sweep.start()
        return sweep

    def cancel_battery_sweep(self):
        with self._battery_lock:
            sweep = self._battery_sweep
        if sweep is not None and sweep.running:
            print(f'[battery] cancelling sweep {sweep.sweep_id}')
            sweep.cancel()

    def battery_snapshot(self) -> Dict:
        """Latest sweep progress + battery fields of its robots."""
        with self._battery_lock:
            sweep = self._battery_sweep
        if sweep is None:
            return {'battery_sweep': None, 'robots': {}}
        return {'battery_sweep': sweep.snapshot(),
                'robots': {n: robot_fields(n, self._battery_cache, sweep)
                           for n in sweep.names}}

    def scan_nearby(self, duration: float, battery: bool = False) -> Dict:
        """
        Fan a BLE scan out to every registered worker concurrently and merge
        the results. A busy/failing/unreachable worker is reported in
        `workers` and never fails the scan. Units already deployed or in the
        fleet roster are dropped. With `battery`, a battery sweep of the
        stale robots starts in the background and every robot carries its
        cached battery fields (see battery_sweep.robot_fields).
        """
        duration = min(max(float(duration), SCAN_MIN_SEC), SCAN_MAX_SEC)
        if self.worker_registry is None:
            return {'registry_loaded': False, 'robots': [], 'workers': []}
        workers = self.worker_registry.all()
        if not workers:
            return {'registry_loaded': True, 'robots': [], 'workers': []}
        with ThreadPoolExecutor(max_workers=len(workers)) as pool:
            results = list(pool.map(
                lambda w: self._agent_scan(w, duration), workers))
        exclude = set(self.instances)
        if self.fleet_node is not None:
            exclude |= set(self.fleet_node.robots)
        robots = merge_scan_results(results, exclude)
        out = {
            'registry_loaded': True,
            'duration_s': duration,
            'robots': robots,
            'workers': [{k: r[k] for k in ('name', 'ok', 'busy', 'error')}
                        for r in results],
        }
        if battery:
            sweep = self.start_battery_sweep(robots)
            for robot in robots:
                robot.update(robot_fields(robot['name'], self._battery_cache,
                                          sweep))
            out['battery_sweep'] = sweep.snapshot() if sweep else None
        return out

    def get_instance(self, sphero_name: str) -> Optional[Dict]:
        """Get information about a specific Sphero instance."""
        if sphero_name not in self.instances:
            return None

        instance = self.instances[sphero_name]
        status = self._instance_status(instance)
        instance['status'] = status

        return {
            'name': instance['name'],
            'port': instance['port'],
            'status': status,
            'added_at': instance['added_at'],
            'url': instance['url'],
            'worker': instance.get('worker'),  # None for local instances
            **self._instance_detail(sphero_name, status),
        }

    def shutdown_all(self):
        """Shutdown all Sphero instances."""
        print("Shutting down all Sphero instances...")
        for name in list(self.instances.keys()):
            self.remove_sphero(name)


# Create Flask app
app = Flask(__name__,
            template_folder=str(Path(get_package_share_directory('multirobot_webserver')) / 'templates'),
            static_folder=str(Path(get_package_share_directory('multirobot_webserver')) / 'static'))
# Re-read templates from disk on each render so a rebuilt index.html is picked
# up without restarting the server (Jinja otherwise caches the compiled template
# in memory for the process lifetime when debug is off).
app.config['TEMPLATES_AUTO_RELOAD'] = True
app.jinja_env.auto_reload = True

# Create instance manager (fleet_node attached in main() after rclpy.init)
manager = SpheroInstanceManager()


# Routes

@app.route('/')
def index():
    """Serve the main multi-robot interface."""
    return render_template('index.html')


@app.route('/api/spheros', methods=['GET'])
def get_spheros():
    """Get list of all Sphero instances."""
    instances = manager.get_all_instances()
    return jsonify({
        'success': True,
        'spheros': instances,
        'count': len(instances)
    })


@app.route('/api/workers', methods=['GET'])
def get_workers():
    """Worker registry snapshot (per-worker capacity/count/free/online + totals)."""
    return jsonify({'success': True, **manager.workers_snapshot()})


@app.route('/api/scan', methods=['GET'])
def scan_nearby():
    """BLE scan across all workers: advertising, not-yet-deployed Spheros.

    Query: duration (s, default 4, clamped 1-10); battery (default 1; 0 =
    no battery sweep). Always 200 once the scan ran; per-worker busy/error
    state is in `workers`. With battery, poll GET /api/scan/battery.
    """
    duration = request.args.get('duration', SCAN_DEFAULT_SEC, type=float)
    if duration is None or duration != duration:  # bad parse / NaN
        duration = SCAN_DEFAULT_SEC
    battery = request.args.get('battery', '1').strip().lower() not in (
        '0', 'false', 'no')
    return jsonify({'success': True,
                    **manager.scan_nearby(duration, battery=battery)})


@app.route('/api/scan/battery', methods=['GET'])
def scan_battery():
    """Battery sweep progress + per-robot battery fields (poll target)."""
    return jsonify({'success': True, **manager.battery_snapshot()})


@app.route('/api/scan_groups', methods=['GET'])
def get_scan_groups():
    """Saved NEARBY scan groups: {groups: {name: [robot names]}}."""
    return jsonify({'success': True, 'groups': list_scan_groups()})


@app.route('/api/scan_groups/<path:group_name>', methods=['PUT'])
def put_scan_group_route(group_name):
    """Create or overwrite a scan group. Body: {robots: [names]}."""
    body = request.get_json(silent=True)
    if not isinstance(body, dict):
        return jsonify({'success': False,
                        'message': 'Invalid JSON body'}), 400
    try:
        groups = put_scan_group(group_name, body.get('robots'))
    except ValueError as exc:
        return jsonify({'success': False, 'message': str(exc)}), 400
    return jsonify({'success': True, 'groups': groups})


@app.route('/api/scan_groups/<path:group_name>', methods=['DELETE'])
def delete_scan_group_route(group_name):
    """Delete a scan group (404 if it doesn't exist)."""
    groups = delete_scan_group(group_name)
    if groups is None:
        return jsonify({'success': False,
                        'message': 'No such group'}), 404
    return jsonify({'success': True, 'groups': groups})


@app.route('/api/spheros/<sphero_name>', methods=['GET'])
def get_sphero(sphero_name):
    """Get information about a specific Sphero."""
    instance = manager.get_instance(sphero_name)
    if instance:
        return jsonify({
            'success': True,
            'sphero': instance
        })
    else:
        return jsonify({
            'success': False,
            'message': f'Sphero {sphero_name} not found'
        }), 404


@app.route('/api/spheros', methods=['POST'])
def add_sphero():
    """Add a new Sphero instance by callsign."""
    data = request.get_json()

    if not data or 'sphero_name' not in data:
        return jsonify({
            'success': False,
            'message': 'Missing sphero_name in request'
        }), 400

    sphero_name = data['sphero_name']
    result = manager.add_sphero(sphero_name)

    if result['success']:
        return jsonify(result), 201
    else:
        return jsonify(result), 400


@app.route('/api/spheros/batch', methods=['POST'])
def add_spheros_batch():
    """Deploy several Spheros at once by callsign.

    Request: {names: [...]}. Per-item failures are reported in `results`
    rather than as HTTP errors; 400 only if `names` is missing/not a
    list/empty after normalization.

    With more than one new robot and more than one usable worker this starts
    a batched deploy job (one robot per worker per batch, spawned with
    fleet_hold, one /fleet/ble_release at the end) and answers 202
    {success, batched: true, job_id, job} at once; poll
    GET /api/deploy_jobs/<job_id>. 409 while a deploy job is running.
    """
    data = request.get_json(silent=True)
    if not data or not isinstance(data.get('names'), list):
        return jsonify({
            'success': False,
            'message': 'Missing names list in request',
        }), 400

    names = [str(n).strip() for n in data['names'] if str(n).strip()]
    if not names:
        return jsonify({
            'success': False,
            'message': 'No callsigns provided',
        }), 400

    active = manager.active_deploy_job()
    if active is not None:
        return _deploy_busy(active.job_id)
    if manager.should_batch_deploy(names):
        try:
            job = manager.start_deploy_job(names)
        except DeployBusy as exc:
            return _deploy_busy(exc.job_id)
        return jsonify({'success': True, 'batched': True,
                        'job_id': job.job_id, 'job': job.snapshot()}), 202

    return jsonify(manager.add_spheros_batch(names)), 200


def _deploy_busy(job_id):
    return jsonify({'success': False, 'job_id': job_id,
                    'message': f'Deploy job {job_id} is still running'}), 409


@app.route('/api/deploy_jobs/latest', methods=['GET'])
def get_latest_deploy_job():
    """Newest deploy job's progress, or job: null."""
    job = manager.get_deploy_job()
    return jsonify({'success': True,
                    'job': job.snapshot() if job is not None else None})


@app.route('/api/deploy_jobs/<job_id>', methods=['GET'])
def get_deploy_job(job_id):
    """Deploy job progress: batches, per-robot worker/state, drops."""
    job = manager.get_deploy_job(job_id)
    if job is None:
        return jsonify({'success': False, 'message': 'No such job'}), 404
    return jsonify({'success': True, 'job': job.snapshot()})


@app.route('/api/deploy_jobs/<job_id>/release', methods=['POST'])
def release_deploy_job(job_id):
    """RELEASE NOW: release every job robot that is holding right now
    (reason 'manual'), staggered like the end of the job, on a background
    thread. Answers at once with the robots planned. The job keeps running."""
    job = manager.get_deploy_job(job_id)
    if job is None:
        return jsonify({'success': False, 'message': 'No such job'}), 404
    planned = job.release_now()
    return jsonify({'success': True, 'released': planned,
                    'job': job.snapshot()})


@app.route('/api/fleet/ble_release', methods=['POST'])
def release_fleet():
    """RELEASE HELD: release every fleet-hold robot at once (spawn_ids
    ['*'], one message, no stagger; the UI asks for confirmation)."""
    seq = manager.publish_ble_release(['*'], 'manual')
    if seq is None:
        return jsonify({'success': False,
                        'message': 'Fleet node not running'}), 503
    return jsonify({'success': True, 'seq': seq})


@app.route('/api/deploy_jobs/<job_id>/cancel', methods=['POST'])
def cancel_deploy_job(job_id):
    """Stop the job after its current batch, then release every robot it
    spawned so nothing is left holding."""
    job = manager.get_deploy_job(job_id)
    if job is None:
        return jsonify({'success': False, 'message': 'No such job'}), 404
    job.cancel()
    return jsonify({'success': True, 'job': job.snapshot()})


@app.route('/api/spheros/batch_delete', methods=['POST'])
def remove_spheros_batch():
    """Detach several Spheros at once.

    Request: {names: [...]}. Per-item failures are reported in `results`.
    """
    data = request.get_json(silent=True)
    if not data or not isinstance(data.get('names'), list):
        return jsonify({
            'success': False,
            'message': 'Missing names list in request',
        }), 400

    names = [str(n).strip() for n in data['names'] if str(n).strip()]
    if not names:
        return jsonify({
            'success': False,
            'message': 'No callsigns provided',
        }), 400

    return jsonify(manager.remove_spheros_batch(names)), 200


@app.route('/api/broadcast_task', methods=['POST'])
def broadcast_task():
    """Fan ONE task (or one concurrent bundle) to every running Sphero.

    Request is EITHER a single task `{task_type, parameters?, start_offset?}`
    OR a concurrent bundle `{tasks:[{task_type, parameters?}, ...],
    start_offset?}`. The manager stamps a single `now` and fans the same
    payload to each unit's /api/task. Task types are NOT whitelisted here (the
    per-instance controller is the authority on unknown types AND on bundle
    lane conflicts, matching single /api/task). 400 on bad body or zero units.
    """
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify({'success': False,
                        'message': 'Invalid JSON body'}), 400

    if 'tasks' in data:
        # Concurrent bundle: validate shape only; the per-instance controller
        # owns lane-conflict and unknown-type rejection.
        tasks = data.get('tasks')
        if not isinstance(tasks, list) or not tasks:
            return jsonify({'success': False,
                            'message': 'tasks must be a non-empty list'}), 400
        for i, item in enumerate(tasks):
            if not isinstance(item, dict):
                return jsonify({'success': False,
                                'message': f'tasks[{i}] must be an object'}), 400
            tt = item.get('task_type')
            if not isinstance(tt, str) or not tt.strip():
                return jsonify({
                    'success': False,
                    'message': f'tasks[{i}].task_type must be a '
                               'non-empty string'}), 400
        task_core = {'tasks': tasks}
    else:
        task_type = data.get('task_type')
        if not isinstance(task_type, str) or not task_type.strip():
            return jsonify({
                'success': False,
                'message': 'task_type must be a non-empty string'}), 400
        task_type = task_type.strip()

        parameters = data.get('parameters', {})
        if not isinstance(parameters, dict):
            return jsonify({'success': False,
                            'message': 'parameters must be a JSON object'}), 400
        task_core = {'task_type': task_type, 'parameters': parameters}

    start_offset = data.get('start_offset', 3.0)
    try:
        start_offset = float(start_offset)
    except (TypeError, ValueError):
        return jsonify({'success': False,
                        'message': 'start_offset must be a number'}), 400
    if start_offset < 0:
        return jsonify({'success': False,
                        'message': 'start_offset must be >= 0'}), 400

    if not manager.instances:
        return jsonify({'success': False,
                        'message': 'No units deployed'}), 400

    return jsonify(
        manager.broadcast_task(task_core, start_offset)), 200


@app.route('/api/ir_formation', methods=['POST'])
def ir_formation():
    """Dispatch a robot-to-robot IR formation across the running fleet.

    Request: `{broadcasters:[{name, followers:[...], evaders:[...]}, ...]}`
    (max 4 broadcasters). The manager assigns one IR channel pair per
    broadcaster and fans the matching ir_broadcast / ir_follow / ir_evade task
    to each unit. 400 on bad body or validation failure.
    """
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or not isinstance(data.get('broadcasters'),
                                                     list):
        return jsonify({'success': False,
                        'message': 'broadcasters must be a list'}), 400

    result = manager.dispatch_ir_formation(data['broadcasters'])
    return jsonify(result), (200 if result.get('success') else 400)


@app.route('/api/ir_stop', methods=['POST'])
def ir_stop():
    """Clear all robot-to-robot IR behavior fleet-wide (no body required)."""
    return jsonify(manager.stop_all_ir()), 200


@app.route('/api/spheros/<sphero_name>', methods=['DELETE'])
def remove_sphero(sphero_name):
    """Remove a Sphero instance."""
    result = manager.remove_sphero(sphero_name)

    if result['success']:
        return jsonify(result), 200
    else:
        return jsonify(result), 404


@app.route('/health', methods=['GET'])
def health():
    """Health check endpoint."""
    return jsonify({
        'status': 'healthy',
        'sphero_count': len(manager.instances),
    })


_ros_executor: Optional[MultiThreadedExecutor] = None
_shutting_down = False


def signal_handler(sig, frame):
    """Handle shutdown signal (idempotent — re-entrant SIGINT from ros2 launch is ignored)."""
    global _shutting_down
    if _shutting_down:
        return
    _shutting_down = True
    print("\nShutting down multi-robot web server...")
    manager.shutdown_all()
    if _ros_executor is not None:
        _ros_executor.shutdown()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0)


def main():
    """Main entry point."""
    global _ros_executor
    import logging

    # Configure logging - suppress werkzeug (Flask) HTTP request logs
    log = logging.getLogger('werkzeug')
    log.setLevel(logging.ERROR)  # Only show errors, not routine GET/POST requests

    # Register signal handler
    signal.signal(signal.SIGINT, signal_handler)

    # Bring up ROS and the fleet node
    rclpy.init()
    fleet_node = FleetNode()
    manager.fleet_node = fleet_node
    _ros_executor = MultiThreadedExecutor()
    _ros_executor.add_node(fleet_node)
    threading.Thread(target=_ros_executor.spin, daemon=True).start()

    print("="*60)
    print("Multi-Robot Sphero Web Server")
    print("="*60)
    # Localization is provided externally by the overhead Kinect
    # (kinect_field_tracking), launched separately from this web server.
    print(f"External localization: {manager.external_localization_enabled}")

    # Run Flask app
    print("-"*60)
    print("Starting server on http://localhost:5000")
    print("Foxglove bridge runs separately: "
          "ros2 launch multirobot_webserver foxglove_bridge.launch.py")
    print("Press Ctrl+C to shutdown")
    print("="*60)

    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)


if __name__ == '__main__':
    main()
