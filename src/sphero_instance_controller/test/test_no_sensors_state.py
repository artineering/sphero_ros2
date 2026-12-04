"""
/sphero/<ns>/sensors and /sphero/<ns>/state are no longer published; their
consumers read /status, /motion_cmd and /localization/<ns>/position instead.

rclpy-free: unbound methods on stand-in objects (see test_ble_liveness).
"""
import json
import types
from unittest.mock import MagicMock

import pytest

pytest.importorskip('rclpy')

from geometry_msgs.msg import PoseStamped  # noqa: E402,I100
from std_msgs.msg import String  # noqa: E402,I201

from sphero_instance_controller.core.sphero.sphero import Sphero  # noqa: E402,I100
from test_ble_liveness import dev  # noqa: E402,I201


def test_device_controller_publishes_no_sensors_or_state():
    n = object.__new__(dev.SpheroInstanceDeviceController)
    n.topic_prefix = 'sphero/SB_TEST'
    n.sphero = Sphero(MagicMock(), MagicMock(), 'SB-TEST')
    n.create_publisher = MagicMock()
    dev.SpheroInstanceDeviceController._create_publishers(n)
    topics = {c.args[1] for c in n.create_publisher.call_args_list}
    assert 'sphero/SB_TEST/status' in topics
    assert 'sphero/SB_TEST/motion_cmd' in topics
    assert not topics & {'sphero/SB_TEST/sensors', 'sphero/SB_TEST/state'}
    assert not hasattr(dev.SpheroInstanceDeviceController, 'publish_sensors')


def test_spin_echoes_commanded_heading():
    s = Sphero(MagicMock(), MagicMock(), 'SB-TEST')
    seen = []
    s.on_motion = lambda speed, heading, moving: seen.append((speed, heading, moving))
    s.roll(90, 0)
    s.spin(180, 1.0)
    assert seen[-1] == (0, 270, False)


def test_task_controller_tracks_localization_and_motion_cmd():
    from sphero_instance_controller.sphero_instance_task_controller_node import (
        SpheroInstanceTaskController as Task,
    )
    n = types.SimpleNamespace(current_position={'x': 0.0, 'y': 0.0}, current_heading=0)
    pose = PoseStamped()
    pose.pose.position.x, pose.pose.position.y = 1.5, -2.0
    Task.position_callback(n, pose)
    assert n.current_position == {'x': 1.5, 'y': -2.0}
    Task.motion_cmd_callback(n, String(data=json.dumps(
        {'speed': 60, 'heading': 135, 'is_moving': True})))
    assert n.current_heading == 135
    for bad in ('not json', '{}', '5'):
        Task.motion_cmd_callback(n, String(data=bad))
    assert n.current_heading == 135


def test_websocket_state_update_from_status_and_motion_cmd():
    pytest.importorskip('flask_socketio')
    from sphero_instance_controller.sphero_instance_websocket_server import (
        SpheroInstanceWebSocketServer as Ws,
    )
    n = types.SimpleNamespace(
        sphero_name='SB-TEST', latest_state={}, latest_status={},
        latest_battery={'percentage': 0, 'voltage': 3.9}, last_message_time=0.0,
        socketio=MagicMock())
    n._emit_state = lambda **f: Ws._emit_state(n, **f)
    Ws.status_callback(n, String(data=json.dumps({
        'connection_state': 'connected', 'battery': {'percentage': 64}})))
    Ws.motion_cmd_callback(n, String(data=json.dumps(
        {'speed': 0, 'heading': 45, 'is_moving': False})))
    assert n.latest_state == {
        'toy_name': 'SB-TEST', 'connection_state': 'connected',
        'battery': {'percentage': 64, 'voltage': 3.9},
        'motion': {'speed': 0, 'heading': 45, 'is_moving': False}}
    n.socketio.emit.assert_any_call('state_update', n.latest_state)
    # A pre-connect beacon carries no battery: keep the last one.
    Ws.status_callback(n, String(data=json.dumps({'connection_state': 'connecting'})))
    assert n.latest_state['battery']['percentage'] == 64
    assert n.latest_state['connection_state'] == 'connecting'
