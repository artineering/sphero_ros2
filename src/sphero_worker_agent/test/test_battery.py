#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Tests for the worker agent's POST /battery and the one-shot battery read.

No BLE hardware: the toy and spherov2 Power commands are faked, and the lock
test holds a real flock on a temp lockfile (via SPHERO_BLE_CONNECT_LOCK).
"""

import fcntl
from unittest.mock import MagicMock

import pytest

from sphero_worker_agent import battery_read
from sphero_worker_agent.agent import create_app

TOKEN = 'tok'
AUTH = {'Authorization': f'Bearer {TOKEN}'}


@pytest.fixture
def lock_path(tmp_path, monkeypatch):
    path = tmp_path / 'ble.lock'
    monkeypatch.setenv('SPHERO_BLE_CONNECT_LOCK', str(path))
    return path


def _client(battery_fn, spawned=()):
    manager = MagicMock()
    manager.status.return_value = {'spheros': [{'name': n} for n in spawned]}
    app = create_app(manager, TOKEN, worker_name='rpi4-test',
                     battery_fn=battery_fn)
    return app.test_client()


class _Power:
    """Fake spherov2 Power: values or exceptions per command."""

    def __init__(self, voltage=3.96, charger=2, battery_state=None):
        self.voltage, self.charger, self.battery_state = (
            voltage, charger, battery_state)

    @staticmethod
    def _ret(value):
        if isinstance(value, Exception):
            raise value
        return value

    def get_battery_voltage(self, toy):
        return self._ret(self.voltage)

    def get_charger_state(self, toy):
        return self._ret(self.charger)

    def get_battery_state(self, toy):
        return self._ret(self.battery_state)


# --- read logic -------------------------------------------------------------

def test_voltage_to_pct():
    assert battery_read.voltage_to_pct(3.4) == 0
    assert battery_read.voltage_to_pct(4.1) == 100
    assert battery_read.voltage_to_pct(4.3) == 100
    assert battery_read.voltage_to_pct(3.75) == 50
    assert battery_read.voltage_to_pct(0) is None
    assert battery_read.voltage_to_pct(None) is None


def test_read_toy_charging():
    out = battery_read.read_toy(object(), _Power(voltage=3.96, charger=2))
    assert out['battery_pct'] == 80 and out['battery_voltage'] == 3.96
    assert out['charging'] is True and out['charger_state'] == 'charging'
    assert out['battery_error'] is None and out['battery_read_at'] > 0


def test_read_toy_charged_is_not_charging():
    out = battery_read.read_toy(object(), _Power(charger=3))
    assert out['charging'] is False and out['charger_state'] == 'charged'


def test_read_toy_falls_back_to_battery_state():
    power = _Power(charger=TimeoutError('no reply'), battery_state=1)
    out = battery_read.read_toy(object(), power)
    assert out['charging'] is True and out['charger_state'] == 'charging'
    power = _Power(charger=0, battery_state=3)  # unknown -> OK (off charger)
    out = battery_read.read_toy(object(), power)
    assert out['charging'] is False and out['charger_state'] == 'not_charging'


def test_read_toy_charging_unknown_keeps_battery():
    power = _Power(charger=TimeoutError('x'), battery_state=TimeoutError('y'))
    out = battery_read.read_toy(object(), power)
    assert out['battery_pct'] == 80
    assert out['charging'] is None and out['charger_state'] is None
    assert out['battery_error'].startswith('charging unknown')


def test_read_toy_voltage_failure_raises():
    with pytest.raises(TimeoutError):
        battery_read.read_toy(object(), _Power(voltage=TimeoutError('x')))


def test_read_under_lock_busy_when_held(lock_path):
    holder = open(lock_path, 'w')
    fcntl.flock(holder, fcntl.LOCK_EX | fcntl.LOCK_NB)
    try:
        read = MagicMock()
        assert battery_read.read_under_lock('SB-1', read, 0.2) == ('busy', None)
        read.assert_not_called()
    finally:
        holder.close()
    assert battery_read.read_under_lock(
        'SB-1', lambda n: {'battery_pct': 1}, 0.2) == ('ok', {'battery_pct': 1})


# --- route ------------------------------------------------------------------

def test_route_ok():
    reading = {'battery_pct': 80, 'charging': False}
    fn = MagicMock(return_value=('ok', reading))
    r = _client(fn).post('/battery', json={'name': 'SB-1'}, headers=AUTH)
    assert r.status_code == 200
    assert r.get_json() == {'worker': 'rpi4-test', 'name': 'SB-1', **reading}
    fn.assert_called_once_with('SB-1')


def test_route_requires_auth_and_name():
    fn = MagicMock()
    assert _client(fn).post('/battery', json={'name': 'SB-1'}).status_code == 401
    assert _client(fn).post('/battery', json={}, headers=AUTH).status_code == 400
    fn.assert_not_called()


def test_route_refuses_spawned_robot():
    fn = MagicMock()
    r = _client(fn, spawned=['SB-1']).post('/battery', json={'name': 'SB-1'},
                                           headers=AUTH)
    assert r.status_code == 409 and r.get_json()['busy'] is True
    fn.assert_not_called()


def test_route_busy_not_found_error():
    r = _client(MagicMock(return_value=('busy', None))).post(
        '/battery', json={'name': 'SB-1'}, headers=AUTH)
    assert r.status_code == 409
    r = _client(MagicMock(side_effect=battery_read.ToyNotFound('gone'))).post(
        '/battery', json={'name': 'SB-1'}, headers=AUTH)
    assert r.status_code == 404 and 'not found' in r.get_json()['error']
    r = _client(MagicMock(side_effect=TimeoutError('BLE operation timed out'))
                ).post('/battery', json={'name': 'SB-1'}, headers=AUTH)
    assert r.status_code == 500
    assert r.get_json()['error'] == 'BLE operation timed out'
