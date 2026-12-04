#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Hardware-free tests for the scan battery sweep: cache TTL, per-worker serial
reads, cancel, the manager's /battery client and scan annotation, and the
poll route. Worker HTTP is mocked; no rclpy init.
"""

import threading
import time
import types
from unittest import mock

import requests

from multirobot_webserver import multirobot_webapp as webapp
from multirobot_webserver.battery_sweep import (
    BatteryCache, BatterySweep, robot_fields)
from multirobot_webserver.multirobot_webapp import SpheroInstanceManager
from multirobot_webserver.worker_registry import WorkerRegistry


def _reading(pct=80, charging=False, at=None):
    at = time.time() if at is None else at
    return {'battery_pct': pct, 'battery_voltage': 3.96,
            'charging': charging,
            'charger_state': 'charging' if charging else 'not_charging',
            'battery_read_at': at, 'battery_error': None}


class _Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


# --- cache -------------------------------------------------------------------

def test_cache_fresh_until_ttl():
    clock = _Clock()
    cache = BatteryCache(ttl=120, wall=clock)
    assert not cache.is_fresh('SB-1')
    cache.put('SB-1', _reading(at=1000.0))
    clock.t = 1119.0
    assert cache.is_fresh('SB-1')
    clock.t = 1121.0
    assert not cache.is_fresh('SB-1')


def test_cache_failure_keeps_values_but_is_not_fresh():
    clock = _Clock()
    cache = BatteryCache(wall=clock)
    cache.put('SB-1', _reading(pct=55))
    cache.put('SB-1', {'battery_error': 'not found'})
    entry = cache.get('SB-1')
    assert entry['battery_pct'] == 55 and entry['battery_error'] == 'not found'
    assert not cache.is_fresh('SB-1')
    assert robot_fields('SB-1', cache, None)['battery_status'] == 'error'


def test_robot_fields_unknown_robot_all_null():
    out = robot_fields('SB-X', BatteryCache(), None)
    assert out['battery_status'] == 'none'
    assert out['battery_pct'] is None and out['charging'] is None


# --- sweep -------------------------------------------------------------------

def test_sweep_serial_per_worker_parallel_across():
    active = {}
    overlap = []
    lock = threading.Lock()
    both_started = threading.Barrier(2, timeout=5)

    def read(worker, name):
        with lock:
            if active.get(worker):
                overlap.append(worker)
            active[worker] = True
        if name in ('A1', 'B1'):
            both_started.wait()  # proves the two workers run concurrently
        with lock:
            active[worker] = False
        return _reading()

    cache = BatteryCache()
    sweep = BatterySweep('s1', [('A1', 'w1'), ('B1', 'w2'), ('A2', 'w1')],
                         read=read, cache=cache)
    sweep.run_sync()
    assert overlap == []
    snap = sweep.snapshot()
    assert snap['state'] == 'done' and snap['done'] == 3 and snap['total'] == 3
    assert all(cache.is_fresh(n) for n in ('A1', 'A2', 'B1'))


def test_sweep_read_exception_recorded_as_error():
    def read(worker, name):
        raise RuntimeError('boom')

    cache = BatteryCache()
    sweep = BatterySweep('s1', [('A1', 'w1')], read=read, cache=cache)
    sweep.run_sync()
    assert 'boom' in cache.get('A1')['battery_error']
    assert robot_fields('A1', cache, sweep)['battery_status'] == 'error'


def test_sweep_cancel_stops_after_read_in_flight():
    gate = threading.Event()
    seen = []

    def read(worker, name):
        seen.append(name)
        gate.wait(5)
        return _reading()

    cache = BatteryCache()
    sweep = BatterySweep('s1', [('A1', 'w1'), ('A2', 'w1')],
                         read=read, cache=cache)
    sweep.start()
    while not seen:
        pass
    assert robot_fields('A1', cache, sweep)['battery_status'] == 'reading'
    assert robot_fields('A2', cache, sweep)['battery_status'] == 'pending'
    sweep.cancel()
    gate.set()
    for t in sweep._threads:
        t.join()
    assert seen == ['A1']
    assert sweep.snapshot()['state'] == 'cancelled'
    assert robot_fields('A2', cache, sweep)['battery_status'] == 'none'


def test_empty_sweep_is_done_immediately():
    sweep = BatterySweep('s1', [], read=None, cache=BatteryCache())
    sweep.start()
    assert sweep.snapshot()['state'] == 'done' and not sweep.running


# --- manager -----------------------------------------------------------------

def _registry():
    return WorkerRegistry.from_config({
        'agent': {'token': 'tok'},
        'workers': [{'name': f'rpi4-node0{i}', 'host': f'10.0.0.1{i}'}
                    for i in range(1, 3)],
    })


def _mgr():
    mgr = types.SimpleNamespace(
        worker_registry=_registry(), instances={},
        fleet_node=types.SimpleNamespace(robots={}),
        _battery_lock=threading.Lock(), _battery_cache=BatteryCache(),
        _battery_sweep=None)
    for meth in ('_agent_headers', '_agent_scan', '_agent_battery',
                 'start_battery_sweep', 'battery_snapshot'):
        setattr(mgr, meth, getattr(SpheroInstanceManager, meth)
                .__get__(mgr))
    return mgr


def _resp(status, payload):
    r = mock.Mock(status_code=status)
    r.json.return_value = payload
    return r


def test_agent_battery_ok_and_errors_never_raise():
    mgr = _mgr()
    with mock.patch.object(webapp.requests, 'post',
                           return_value=_resp(200, _reading())) as post:
        out = mgr._agent_battery('rpi4-node01', 'SB-1')
    assert out['battery_pct'] == 80
    assert post.call_args[0][0] == 'http://10.0.0.11:8181/battery'
    assert post.call_args[1]['json'] == {'name': 'SB-1'}
    assert post.call_args[1]['timeout'] == webapp.BATTERY_READ_TIMEOUT
    with mock.patch.object(webapp.requests, 'post',
                           return_value=_resp(409, {'error': 'busy'})):
        assert mgr._agent_battery('rpi4-node01', 'SB-1') == {
            'battery_error': 'busy'}
    with mock.patch.object(webapp.requests, 'post',
                           side_effect=requests.Timeout()):
        assert mgr._agent_battery('rpi4-node01', 'SB-1')[
            'battery_error'].startswith('unreachable')
    assert 'unknown worker' in mgr._agent_battery('nope', 'SB-1')[
        'battery_error']


def _fake_get(url, **kwargs):
    if '10.0.0.11' in url:
        return _resp(200, {'robots': [{'name': 'SB-A', 'rssi': -50}]})
    return _resp(200, {'robots': [{'name': 'SB-B', 'rssi': -60}]})


def test_scan_with_battery_sweeps_best_worker_and_skips_fresh():
    mgr = _mgr()
    mgr._battery_cache.put('SB-B', _reading(pct=33, at=webapp.time.time()))
    posts = []

    def fake_post(url, **kwargs):
        posts.append((url, kwargs['json']['name']))
        return _resp(200, _reading(pct=90, charging=True,
                                   at=webapp.time.time()))

    with mock.patch.object(webapp.requests, 'get', side_effect=_fake_get), \
            mock.patch.object(webapp.requests, 'post', side_effect=fake_post):
        out = SpheroInstanceManager.scan_nearby(mgr, 2.0, battery=True)
        for t in mgr._battery_sweep._threads:
            t.join()
    robots = {r['name']: r for r in out['robots']}
    assert robots['SB-B']['battery_pct'] == 33
    assert robots['SB-B']['battery_status'] == 'ok'
    assert robots['SB-A']['battery_status'] in ('pending', 'reading', 'ok')
    assert out['battery_sweep']['total'] == 1
    assert posts == [('http://10.0.0.11:8181/battery', 'SB-A')]
    snap = mgr.battery_snapshot()
    assert snap['battery_sweep']['state'] == 'done'
    assert snap['robots']['SB-A']['charging'] is True
    assert snap['robots']['SB-A']['battery_pct'] == 90


def test_scan_without_battery_has_no_battery_fields():
    mgr = _mgr()
    with mock.patch.object(webapp.requests, 'get', side_effect=_fake_get), \
            mock.patch.object(webapp.requests, 'post') as post:
        out = SpheroInstanceManager.scan_nearby(mgr, 2.0)
    post.assert_not_called()
    assert 'battery_sweep' not in out
    assert 'battery_pct' not in out['robots'][0]


def test_running_sweep_is_not_doubled():
    mgr = _mgr()
    running = mock.Mock(running=True)
    mgr._battery_sweep = running
    assert mgr.start_battery_sweep([{'name': 'SB-A',
                                     'best_worker': 'rpi4-node01'}]) is running


def test_battery_route():
    client = webapp.app.test_client()
    with mock.patch.object(webapp.manager, 'battery_snapshot',
                           return_value={'battery_sweep': None,
                                         'robots': {}}):
        r = client.get('/api/scan/battery')
    assert r.status_code == 200
    assert r.get_json() == {'success': True, 'battery_sweep': None,
                            'robots': {}}
