#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Battery sweep of scanned (not deployed) Spheros.

Advertisements carry no battery data, so every robot needs a short BLE
connect on a worker. A BatterySweep reads each robot on the worker that heard
it best, one robot at a time per worker (BlueZ rejects parallel connects on
one adapter) and all workers in parallel. Results land in a BatteryCache;
entries younger than CACHE_TTL_SEC are not re-read, failed reads never count
as fresh.

Pure logic, no Flask/HTTP. The manager supplies
  read(worker, name) -> dict with the BATTERY_KEYS reading fields, or
                        {'battery_error': str} on failure (must not raise).
"""

import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

CACHE_TTL_SEC = 120.0

# Reading fields stored per robot (see the worker agent's POST /battery).
READING_KEYS = ('battery_pct', 'battery_voltage', 'charging',
                'charger_state', 'battery_read_at', 'battery_error')


def empty_fields(status: str = 'none') -> Dict:
    out = {k: None for k in READING_KEYS}
    out['battery_status'] = status
    return out


class BatteryCache:
    """Latest reading per robot name; thread-safe."""

    def __init__(self, ttl: float = CACHE_TTL_SEC, wall=time.time):
        self.ttl = ttl
        self._wall = wall
        self._lock = threading.Lock()
        self._entries: Dict[str, Dict] = {}

    def put(self, name: str, reading: Dict):
        entry = {k: reading.get(k) for k in READING_KEYS}
        if entry['battery_read_at'] is None and entry['battery_pct'] is None:
            # Failed read: keep the last good values, record the error.
            with self._lock:
                old = self._entries.get(name)
            if old is not None and old['battery_pct'] is not None:
                entry = {**old, 'battery_error': entry['battery_error'],
                         'failed_at': self._wall()}
            else:
                entry['failed_at'] = self._wall()
        with self._lock:
            self._entries[name] = entry

    def get(self, name: str) -> Optional[Dict]:
        with self._lock:
            entry = self._entries.get(name)
            return dict(entry) if entry is not None else None

    def is_fresh(self, name: str) -> bool:
        """A good reading (no later failure) younger than the TTL."""
        entry = self.get(name)
        if entry is None or entry.get('failed_at') is not None:
            return False
        read_at = entry.get('battery_read_at')
        return read_at is not None and self._wall() - read_at < self.ttl


class BatterySweep:
    """One sweep: per-worker serial reads, workers in parallel."""

    def __init__(self, sweep_id: str, assignments: Sequence[Tuple[str, str]],
                 read: Callable[[str, str], Dict], cache: BatteryCache,
                 wall=time.time):
        """assignments: (name, worker) pairs, in the order to read them."""
        self.sweep_id = sweep_id
        self._read = read
        self._cache = cache
        self._wall = wall
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._by_worker: Dict[str, List[str]] = {}
        for name, worker in assignments:
            self._by_worker.setdefault(worker, []).append(name)
        self.names = [n for n, _ in assignments]
        self._pending = set(self.names)
        self._reading: set = set()
        self._done: set = set()
        self.started_at: Optional[float] = None
        self.finished_at: Optional[float] = None
        self.cancelled = False
        self._threads: List[threading.Thread] = []
        self._workers_left = len(self._by_worker)

    @property
    def running(self) -> bool:
        return self.started_at is not None and self.finished_at is None

    def start(self):
        self.started_at = self._wall()
        if not self._by_worker:
            self.finished_at = self.started_at
            return
        for worker, names in self._by_worker.items():
            t = threading.Thread(target=self._run_worker, args=(worker, names),
                                 name=f'battery-sweep-{worker}', daemon=True)
            self._threads.append(t)
        for t in self._threads:
            t.start()

    def run_sync(self):
        """Start and wait (tests)."""
        self.start()
        for t in self._threads:
            t.join()

    def cancel(self):
        """Stop after the read in flight on each worker."""
        self._cancel.set()

    def _run_worker(self, worker: str, names: List[str]):
        for name in names:
            if self._cancel.is_set():
                break
            with self._lock:
                self._pending.discard(name)
                self._reading.add(name)
            try:
                reading = self._read(worker, name)
            except Exception as exc:  # noqa: BLE001 - read must not kill sweep
                reading = {'battery_error': f'{exc.__class__.__name__}: {exc}'}
            self._cache.put(name, reading)
            with self._lock:
                self._reading.discard(name)
                self._done.add(name)
        with self._lock:
            if self._cancel.is_set():
                self.cancelled = True
                self._pending.clear()
            self._workers_left -= 1
            if self._workers_left == 0:
                self.finished_at = self._wall()

    def status_of(self, name: str) -> Optional[str]:
        with self._lock:
            if name in self._reading:
                return 'reading'
            if name in self._pending:
                return 'pending'
        return None

    def snapshot(self) -> Dict:
        with self._lock:
            if self.finished_at is not None:
                state = 'cancelled' if self.cancelled else 'done'
            else:
                state = 'running'
            return {
                'id': self.sweep_id,
                'state': state,
                'total': len(self.names),
                'done': len(self._done),
                'started_at': self.started_at,
                'finished_at': self.finished_at,
            }


def robot_fields(name: str, cache: BatteryCache,
                 sweep: Optional[BatterySweep]) -> Dict:
    """Battery fields for one robot: cached values + battery_status."""
    status = sweep.status_of(name) if sweep is not None else None
    entry = cache.get(name)
    if entry is None:
        return empty_fields(status or 'none')
    out = {k: entry.get(k) for k in READING_KEYS}
    if status is None:
        status = 'error' if entry.get('failed_at') is not None else 'ok'
    out['battery_status'] = status
    return out
