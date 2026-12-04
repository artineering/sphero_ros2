# Simplify the link LED window

**Status:** deferred, agreed 2026-09-21. Not started.

## Problem

The per-robot lit window added on 2026-08-31 is over-built and error-prone.

1. `_probe_one` returns `(ok, blob_idx, pre)`. The third value is a raw camera
   frame that exists only so `_run_linking` can hand it back to `_wait_dark`.
   It broke `test_link_binds_bijectively`, and the test was edited to match the
   awkward signature rather than the signature being fixed.
2. The LED lifecycle is split across three functions — `_probe_one` turns them
   on, `_run_linking` turns them off, `_calibrate_aim` assumes the caller left
   them on. One invariant, three owners, nothing enforcing it. That is the same
   class of bug this work was meant to fix (`_calibrate_aim` used to light the
   LEDs and never clear them).
3. `_link_leds_on` is called inside the 0.2 s camera-poll loop, so three BLE
   writes fire every poll (~90 per 6 s probe, up from ~30 before). It runs on
   the device controller's single thread, which also owns the 5 s heartbeat
   timer — see the status-staleness investigation.

## Shape to move to

```python
for name in targets:
    self._link_leds_on(name)
    try:
        ok, blob_idx = self._probe_one(name, centres, used)
        if ok:
            b = blobs[blob_idx]
            if not skip_compass:
                self._calibrate_aim(name, b)
            self._lock_tracker(name, b['x_cm'], b['y_cm'])
            ...
    finally:
        self._link_leds_off(name)
        time.sleep(self._reset_settle)
```

- `_probe_one` back to `(ok, idx)`; it grabs its own `pre` and only polls.
  `test_node_sim.py::test_link_binds_bijectively` reverts to a 2-tuple stub.
- Delete `_wait_dark`. The 2 s `reset_settle` after LEDs-off covers it; a BLE
  write lands well inside that.
- On/off become a matched pair in `try/finally` — the only structure that
  guarantees the robot goes dark on every path, exceptions included.
- No LED write inside the poll loop. Set once per window; if the stomp guard is
  still wanted, refresh at ~1 s, not 0.2 s.

Net: ~30 lines removed, one invariant in one place, ~90 BLE writes per probe
down to ~6.

## Verify

- `pytest src/overhead_tracking/test` green with the test reverted to 2-tuple.
- Live: `detect_spheros` then `link_spheros` with `skip_compass: false` —
  exactly one robot lit at a time, all go dark between probes, and the
  webserver does not drop the robot to `failed` during the run.
