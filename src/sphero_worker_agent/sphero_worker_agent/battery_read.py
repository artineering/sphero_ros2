#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
One-shot battery read of an advertising (not deployed) Sphero.

Connects with the raw spherov2 Toy context manager, NOT SpheroEduAPI: the
EduAPI wakes the robot and starts the sensor stream on enter and puts it to
sleep on exit. The raw toy only connects, handshakes and closes.

BOLT in spherov2 0.13.0 has no get_battery_percentage, so the percentage is
derived from the voltage with the same linear map the device controller uses
(core/sphero/state.py update_battery_from_device). Charging comes from
Power.get_charger_state (cid 31, untested upstream), falling back to
Power.get_battery_state (cid 4); null if neither answers.

The read runs under the per-host BLE flock (ble_scan.ble_lock), the same one
the device controllers hold around scan+connect, so it never overlaps a
controller's connect on this adapter.
"""

import time

from sphero_worker_agent import ble_scan

# Same map as the device controller's voltage fallback.
MIN_VOLTAGE = 3.4
MAX_VOLTAGE = 4.1

FIND_TIMEOUT_S = 5.0
CONNECT_TIMEOUT_S = 10.0
RESPONSE_TIMEOUT_S = 3.0
LOCK_WAIT_S = 30.0

# spherov2 ChargerStates (get_charger_state) -> charger_state string.
CHARGER_STATES = {0: 'unknown', 1: 'not_charging', 2: 'charging', 3: 'charged'}
# spherov2 BatteryStates (get_battery_state) -> charger_state string.
# OK/LOW/CRITICAL are the off-charger states.
BATTERY_STATES = {0: 'charged', 1: 'charging', 2: 'not_charging',
                  3: 'not_charging', 4: 'not_charging', 5: 'not_charging'}


def voltage_to_pct(voltage):
    """Linear 3.4 V = 0 % .. 4.1 V = 100 %, clamped; None for no reading."""
    if voltage is None or voltage <= 0:
        return None
    pct = (voltage - MIN_VOLTAGE) / (MAX_VOLTAGE - MIN_VOLTAGE) * 100
    return max(0, min(100, int(pct)))


def read_charger_state(toy, power):
    """Return (charger_state, error). Tries charger state, then battery state."""
    errors = []
    try:
        state = CHARGER_STATES.get(int(power.get_charger_state(toy)))
        if state is not None and state != 'unknown':
            return state, None
        errors.append(f'charger_state={state}')
    except Exception as exc:  # noqa: BLE001 - untested command on BOLT
        errors.append(f'get_charger_state: {exc!r}')
    try:
        state = BATTERY_STATES.get(int(power.get_battery_state(toy)))
        if state is not None:
            return state, None
        errors.append('battery_state unknown')
    except Exception as exc:  # noqa: BLE001
        errors.append(f'get_battery_state: {exc!r}')
    return None, '; '.join(errors)


def read_toy(toy, power):
    """Read voltage + charger state from a connected toy."""
    voltage = float(power.get_battery_voltage(toy))
    charger_state, charger_error = read_charger_state(toy, power)
    return {
        'battery_pct': voltage_to_pct(voltage),
        'battery_voltage': round(voltage, 2),
        'charging': (None if charger_state is None
                     else charger_state == 'charging'),
        'charger_state': charger_state,
        'battery_read_at': time.time(),
        'battery_error': (f'charging unknown: {charger_error}'
                          if charger_error else None),
    }


class ToyNotFound(Exception):
    """The robot was not advertising during the find."""


def read_battery(name):
    """Find, connect, read, close. Raises on failure; always closes the toy."""
    from spherov2 import scanner
    from spherov2.adapter.bleak_adapter import BleakAdapter
    from spherov2.commands.power import Power

    class _Adapter(BleakAdapter):
        connect_timeout = CONNECT_TIMEOUT_S

    try:
        toy = scanner.find_toy(toy_name=name, timeout=FIND_TIMEOUT_S,
                               adapter=_Adapter)
    except scanner.ToyNotFoundError as exc:
        raise ToyNotFound(str(exc)) from None
    toy.response_timeout = RESPONSE_TIMEOUT_S
    with toy:
        return read_toy(toy, Power)


def read_under_lock(name, read_fn=read_battery, lock_wait=LOCK_WAIT_S):
    """Read under the per-host BLE flock. ('busy', None) or ('ok', reading)."""
    with ble_scan.ble_lock(lock_wait) as acquired:
        if not acquired:
            return 'busy', None
        return 'ok', read_fn(name)
