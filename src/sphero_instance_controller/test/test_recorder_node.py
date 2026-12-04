"""Offline tests for the run recorder's pure helpers (no robot, no ros2 bag).

Run against the BUILT package (srv module resolves from install), e.g.:
    python3 -m pytest --noconftest src/sphero_instance_controller/test/test_recorder_node.py
"""
import os
import shutil

import pytest

from multirobot_msgs.msg import FleetPolicy

from sphero_instance_controller.sphero_instance_recorder_node import (
    IDLE, CONFIGURED, RECORDING, ENDED,
    policy_run_id, publish_bag, transition_error, utc_stamp,
)


def test_utc_stamp_format():
    assert utc_stamp(0) == '19700101_000000Z'
    assert utc_stamp(1795010000) == '20261118_135320Z'


@pytest.mark.parametrize('op,ok_states', [
    ('configure', {IDLE, ENDED}),
    ('start', {CONFIGURED}),
    ('end', {CONFIGURED, RECORDING}),
    ('publish', {ENDED}),
])
def test_transitions(op, ok_states):
    for state in (IDLE, CONFIGURED, RECORDING, ENDED):
        err = transition_error(op, state)
        if state in ok_states:
            assert err is None
        else:
            assert err == f'cannot {op} in state {state}'


def _policy(policy_id='grid', sec=0, now=0.0):
    msg = FleetPolicy()
    msg.policy_id = policy_id
    msg.header.stamp.sec = sec
    msg.now = now
    return msg


def test_run_id_prefers_header_stamp():
    assert policy_run_id(_policy(sec=0, now=1.0)) == 'grid_19700101_000001Z'
    assert policy_run_id(_policy(sec=60, now=1.0)) == 'grid_19700101_000100Z'


def test_run_id_sanitized_and_defaulted():
    assert policy_run_id(_policy('a b/c', now=1.0)) == 'a_b_c_19700101_000001Z'
    assert policy_run_id(_policy('', now=1.0)) == 'policy_19700101_000001Z'


def test_run_id_empty_without_time():
    assert policy_run_id(_policy()) == ''


def _make_bag(path):
    os.makedirs(path)
    with open(os.path.join(path, 'bag_0.mcap'), 'wb') as f:
        f.write(b'x' * 1000)
    with open(os.path.join(path, 'metadata.yaml'), 'w') as f:
        f.write('rosbag2_bagfile_information: {}\n')


def test_publish_moves_bag(tmp_path):
    src = str(tmp_path / 'sd' / 'SB-1' / 'bag')
    dest = str(tmp_path / 'ssd' / 'run1' / 'bag')
    _make_bag(src)
    publish_bag(src, dest)
    assert not os.path.exists(src)
    assert sorted(os.listdir(dest)) == ['bag_0.mcap', 'metadata.yaml']
    assert not os.path.exists(dest + '.partial')


def test_publish_refuses_existing_dest(tmp_path):
    src, dest = str(tmp_path / 'src'), str(tmp_path / 'dest')
    _make_bag(src)
    os.makedirs(dest)
    with pytest.raises(FileExistsError):
        publish_bag(src, dest)
    assert os.path.exists(os.path.join(src, 'bag_0.mcap'))


def test_publish_failure_keeps_source(tmp_path, monkeypatch):
    src, dest = str(tmp_path / 'src'), str(tmp_path / 'dest')
    _make_bag(src)

    def short_copy(s, d, *a, **k):   # simulate a truncated NFS write
        shutil.copyfile(s, d)
        with open(d, 'r+b') as f:
            f.truncate(1)

    real_copytree = shutil.copytree
    monkeypatch.setattr(shutil, 'copytree',
                        lambda s, d: real_copytree(s, d, copy_function=short_copy))
    with pytest.raises(IOError):
        publish_bag(src, dest)
    assert os.path.exists(os.path.join(src, 'bag_0.mcap'))
    assert not os.path.exists(dest)
    assert not os.path.exists(dest + '.partial')
