#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Sphero Instance Recorder Node.

Records one rosbag (mcap) per run through a `ros2 bag record` child process.
Four services drive a run:

    configure_run (ConfigureRun) - create a paused bag with a timestamped name
    start_run     (Trigger)      - resume the paused recorder
    end_run       (Trigger)      - stop the recorder, finalize the bag
    publish_run   (Trigger)      - move the bag to the shared SSD

Modes (parameter `mode`):
  sphero  - per-Sphero, services under sphero/<name>/recorder/. Records
            /sphero/<name>/* and /localization/<name>/* to `local_dir`
            (the worker's microSD); publish_run copies it to `publish_dir`.
  central - one per fleet on rpi5, services under ~/. Records the overhead
            tracker, every /localization/* topic and /fleet/policy straight into
            `publish_dir` (already the SSD), so publish_run only closes the run.

A /fleet/policy with record=true drives the same operations: each member (and
the central recorder) configures + starts a run with a run id shared by the
whole policy, and the run is ended + published when the policy is revoked,
stops recording, or drops this robot.
"""

import os
import re
import shutil
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy

from std_srvs.srv import Trigger
from rosbag2_interfaces.srv import Resume
from multirobot_msgs.msg import FleetPolicy
from sphero_instance_controller.srv import ConfigureRun

IDLE, CONFIGURED, RECORDING, ENDED = 'IDLE', 'CONFIGURED', 'RECORDING', 'ENDED'

# States each operation may be called from.
ALLOWED = {
    'configure': (IDLE, ENDED),
    'start': (CONFIGURED,),
    'end': (CONFIGURED, RECORDING),
    'publish': (ENDED,),
}

RECORDER_READY_TIMEOUT_S = 15.0
RECORDER_STOP_TIMEOUT_S = 15.0


def utc_stamp(t):
    """Epoch seconds -> 'YYYYmmdd_HHMMSSZ' (UTC, sorts across hosts)."""
    return time.strftime('%Y%m%d_%H%M%S', time.gmtime(t)) + 'Z'


def transition_error(op, state):
    """None if `op` is allowed in `state`, else the error message."""
    if state in ALLOWED[op]:
        return None
    return f'cannot {op} in state {state}'


def policy_run_id(msg):
    """Run id shared by every recorder that receives this policy.

    Derived only from fields of the (latched) message, so every member computes
    the same id: '<policy_id>_<UTC of header.stamp, else now>'. '' when the
    message carries no time, because then members could not agree on one.
    """
    if msg.header.stamp.sec > 0:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    elif msg.now > 0.0:
        t = msg.now
    else:
        return ''
    pid = re.sub(r'[^A-Za-z0-9_-]', '_', msg.policy_id) or 'policy'
    return f'{pid}_{utc_stamp(t)}'


def _file_sizes(root):
    sizes = {}
    for dirpath, _dirs, files in os.walk(root):
        for f in files:
            p = os.path.join(dirpath, f)
            sizes[os.path.relpath(p, root)] = os.path.getsize(p)
    return sizes


def publish_bag(src, dest):
    """Move bag dir `src` to `dest` across filesystems: copy, verify, swap, delete.

    Copies to '<dest>.partial', checks file list and sizes match, renames into
    place, and only then removes `src`. On any failure the partial copy is
    removed, `src` is kept, and the exception propagates.
    """
    if os.path.exists(dest):
        raise FileExistsError(f'{dest} already exists')
    partial = dest + '.partial'
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    shutil.rmtree(partial, ignore_errors=True)
    try:
        shutil.copytree(src, partial)
        if _file_sizes(partial) != _file_sizes(src):
            raise IOError(f'copy of {src} does not match the source')
        os.rename(partial, dest)
    except BaseException:
        shutil.rmtree(partial, ignore_errors=True)
        raise
    shutil.rmtree(src)


class SpheroRecorderNode(Node):
    """Per-Sphero (or central) rosbag recorder with a configure/start/end/publish API."""

    def __init__(self, sphero_name, mode, local_dir, publish_dir):
        self.central = mode == 'central'
        self.sphero_name = sphero_name
        ns = 'central' if self.central else sphero_name.replace('-', '_')
        super().__init__('central_recorder' if self.central else f'sphero_recorder_{ns}')

        self.local_dir = os.path.expanduser(local_dir)
        self.publish_dir = os.path.expanduser(publish_dir)
        self.bag_node = f'bag_recorder_{ns}'
        if self.central:
            self.topic_regex = '^/overhead_tracker_node/.*|^/localization/.*|^/fleet/policy$'
            prefix = '~'
        else:
            self.topic_regex = f'^/sphero/{ns}/.*|^/localization/{ns}/.*'
            prefix = f'sphero/{ns}/recorder'

        self.state = IDLE
        self.run_id = ''
        self.bag_path = ''
        self.dest_path = ''
        self.process = None
        self._policy_run_id = None   # run id of the policy-driven run, if any
        self._lock = threading.Lock()

        group = MutuallyExclusiveCallbackGroup()
        self._client_group = ReentrantCallbackGroup()
        self._resume_client = self.create_client(
            Resume, f'/{self.bag_node}/resume', callback_group=self._client_group)

        self.create_service(ConfigureRun, f'{prefix}/configure_run',
                            self._srv_configure, callback_group=group)
        self.create_service(Trigger, f'{prefix}/start_run',
                            lambda req, res: self._trigger(self.start_run, res),
                            callback_group=group)
        self.create_service(Trigger, f'{prefix}/end_run',
                            lambda req, res: self._trigger(self.end_run, res),
                            callback_group=group)
        self.create_service(Trigger, f'{prefix}/publish_run',
                            lambda req, res: self._trigger(self.publish_run, res),
                            callback_group=group)

        policy_qos = QoSProfile(depth=1)
        policy_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(FleetPolicy, '/fleet/policy', self._on_policy,
                                 policy_qos, callback_group=group)

        srv_ns = self.resolve_service_name(prefix + '/configure_run').rsplit('/', 1)[0]
        self.get_logger().info(
            f'Recorder ready ({"central" if self.central else sphero_name}), '
            f'services under {srv_ns}')

    # ===== Operations (each returns (success, message)) =====

    def configure_run(self, run_id=''):
        with self._lock:
            err = transition_error('configure', self.state)
            if err:
                return False, err
            warn = ''
            if self.state == ENDED and not self.central:
                warn = f' (previous bag left unpublished at {self.bag_path})'
            prefix = 'central' if self.central else self.sphero_name
            name = f'{prefix}_{utc_stamp(time.time())}'
            run_parts = [run_id] if run_id else []
            base = self.publish_dir if self.central else self.local_dir
            bag_path = os.path.join(base, *run_parts, name)
            if os.path.exists(bag_path):
                return False, f'{bag_path} already exists'
            os.makedirs(os.path.dirname(bag_path), exist_ok=True)
            # Same process group as this node (no setpgrp), so the instance
            # teardown's killpg reaches the recorder too.
            self.process = subprocess.Popen([
                'ros2', 'bag', 'record', '-s', 'mcap', '--start-paused',
                '--disable-keyboard-controls', '--node-name', self.bag_node,
                '-o', bag_path, '-e', self.topic_regex,
            ], stdin=subprocess.DEVNULL)
            self.run_id = run_id
            self.bag_path = bag_path
            self.dest_path = (bag_path if self.central
                              else os.path.join(self.publish_dir, *run_parts, name))
            self.state = CONFIGURED
            self.get_logger().info(f'Configured run: {bag_path}{warn}')
            return True, bag_path + warn

    def start_run(self):
        with self._lock:
            err = transition_error('start', self.state)
            if err:
                return False, err
            if not self._resume_client.wait_for_service(timeout_sec=RECORDER_READY_TIMEOUT_S):
                return False, f'recorder /{self.bag_node} not ready'
            done = threading.Event()
            future = self._resume_client.call_async(Resume.Request())
            future.add_done_callback(lambda _f: done.set())
            if not done.wait(RECORDER_READY_TIMEOUT_S) or future.result() is None:
                return False, 'resume call failed'
            self.state = RECORDING
            self.get_logger().info(f'Recording: {self.bag_path}')
            return True, self.bag_path

    def end_run(self):
        with self._lock:
            err = transition_error('end', self.state)
            if err:
                return False, err
            self._stop_process()
            self.state = ENDED
            if not os.path.exists(os.path.join(self.bag_path, 'metadata.yaml')):
                msg = f'bag ended without metadata.yaml: {self.bag_path}'
                self.get_logger().warning(msg)
                return False, msg
            self.get_logger().info(f'Ended run: {self.bag_path}')
            return True, self.bag_path

    def publish_run(self):
        with self._lock:
            err = transition_error('publish', self.state)
            if err:
                return False, err
            if not self.central:   # central bags are written on the SSD already
                try:
                    publish_bag(self.bag_path, self.dest_path)
                except Exception as e:
                    msg = f'publish failed, bag kept at {self.bag_path}: {e}'
                    self.get_logger().error(msg)
                    return False, msg
                if self.run_id:   # drop the now-empty local <run_id>/ dir
                    try:
                        os.rmdir(os.path.dirname(self.bag_path))
                    except OSError:
                        pass
            self.state = IDLE
            self.get_logger().info(f'Published run: {self.dest_path}')
            return True, self.dest_path

    def _stop_process(self):
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=RECORDER_STOP_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.process = None

    # ===== ROS callbacks =====

    def _srv_configure(self, request, response):
        response.success, response.message = self.configure_run(request.run_id)
        response.bag_path = self.bag_path if response.success else ''
        return response

    @staticmethod
    def _trigger(op, response):
        response.success, response.message = op()
        return response

    def _on_policy(self, msg):
        is_member = self.central or any(
            m.replace('-', '_') == self.sphero_name.replace('-', '_') for m in msg.members)
        want = msg.active and msg.record and is_member
        run_id = policy_run_id(msg) if want else ''

        # Leaving the policy run: revoked, record off, not a member, or a new run.
        if self._policy_run_id and run_id != self._policy_run_id:
            self.get_logger().info(f'Policy run {self._policy_run_id} over')
            self._policy_run_id = None
            for op in (self.end_run, self.publish_run):
                ok, text = op()
                if not ok:
                    self.get_logger().error(f'policy run close: {text}')

        if not want or run_id == self._policy_run_id:
            return
        if not run_id:
            self.get_logger().error(
                'record=true but the policy has no header.stamp or now: '
                'members cannot share a run id, not recording')
            return
        for op in (lambda: self.configure_run(run_id), self.start_run):
            ok, text = op()
            if not ok:
                self.get_logger().error(f'policy run {run_id}: {text}')
                return
        self._policy_run_id = run_id

    def destroy_node(self):
        self._stop_process()
        super().destroy_node()


def main(args=None):
    """Main entry point for the Sphero instance recorder node."""
    rclpy.init(args=args)
    temp_node = rclpy.create_node('temp_recorder_param_node')
    temp_node.declare_parameter('sphero_name', '')
    temp_node.declare_parameter('mode', 'sphero')
    temp_node.declare_parameter('local_dir', '~/sphero_runs')
    temp_node.declare_parameter('publish_dir', '/home/svaghela/sphero_ros2/recordings/runs')
    p = {k: temp_node.get_parameter(k).value
         for k in ('sphero_name', 'mode', 'local_dir', 'publish_dir')}
    temp_node.destroy_node()

    if p['mode'] not in ('sphero', 'central'):
        raise ValueError(f"mode must be 'sphero' or 'central', got {p['mode']!r}")
    if p['mode'] == 'sphero' and not p['sphero_name']:
        raise ValueError(
            "The 'sphero_name' parameter is required in sphero mode: "
            "--ros-args -p sphero_name:=<YOUR_SPHERO_NAME>")

    node = SpheroRecorderNode(**p)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
