#!/usr/bin/env python3
"""Rotate the 4x4 grid: outer ring (12 perimeter cells) clockwise, inner ring
(4 centre cells) counter-clockwise, one full lap each, closed-loop on the LIVE
overhead tracker (it does not touch the camera).

Every cell is occupied, so robots move in LOCKSTEP STEPS: in each step every
robot of a moving ring drives one cell along its ring at the same time, into
the cell its neighbour is vacating. Outer ring moves every step (12 per lap),
inner ring on steps 3, 6, 9, 12 (4 per lap), so both finish together back on
their start cells. Barrier between steps: all movers settled (or the step
timeout hit -> speed 0), and each must be within SNAP_CM of its new cell, else
the run stops.

Drive logic per move is scripts/grid_goto.py's (imported constants, pure
functions and Fleet; the pass loop is copied and run in one thread per mover):
face at speed 0, roll at SPEED 50, re-aim every 0.5 s, COAST/LONG/SHORT stop
rule, up to 2 correction passes, stale-pose / direction / proximity guards.
The proximity guard (9 cm and closing) applies to every other robot, including
the ring neighbour ahead and robots not moving this step. Ctrl+C stops every
robot (speed 0). Log: ~/overhead_field/ring_rotate_<stamp>/log.csv.

Usage (ROS sourced, overhead node TRACKING):
  python3 scripts/ring_rotate.py [--dry-run] [--laps 1] [--step-timeout S]
"""
import argparse
import json
import math
import os
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from grid_goto import (CORRECTION_PASSES, DIR_GUARD_DEG, DIR_GUARD_MIN_CM, FACE_S,
                       Fleet, LONG_CM, PATH_CLEAR_CM, PROX_STOP_CM, REAIM_DEADBAND, REAIM_S,
                       SETTLE_S, SPEED, TOL_CM, bearing_deg, field_to_cmd,
                       offset_from, path_clearance, should_stop, wrap180)

XS = (30.5, 91.4, 152.4, 213.4)
YS = (22.9, 68.6, 114.3, 160.0)
CENTRE = (sum(XS) / 4.0, sum(YS) / 4.0)          # (121.9, 91.45)
SNAP_CM = 20.0
INNER_EVERY = 3                                  # outer steps per inner step
DEFAULT_PLAN = '~/overhead_field/plans/grid_seq_20261118.json'


# ------------------------------------------------------------- pure functions
def cell_xy(c):
    return XS[c[0]], YS[c[1]]


def cell_name(c):
    return f'c{c[0]}{c[1]}'


def angle(c):
    x, y = cell_xy(c)
    return math.degrees(math.atan2(y - CENTRE[1], x - CENTRE[0]))


def rings():
    """(outer cells in CW order, inner cells in CCW order); CW = decreasing angle."""
    cells = [(i, j) for i in range(4) for j in range(4)]
    outer = [c for c in cells if c[0] in (0, 3) or c[1] in (0, 3)]
    inner = [c for c in cells if c not in outer]
    outer.sort(key=angle, reverse=True)
    inner.sort(key=angle)
    for ring in (outer, inner):          # consecutive cells must be grid neighbours
        for a, b in zip(ring, ring[1:] + ring[:1]):
            assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1, (a, b)
    return outer, inner


def snap(poses):
    """{name: (x, y)} -> ({name: cell}, errors list)."""
    out, errs, used = {}, [], {}
    for n, p in sorted(poses.items()):
        if p is None:
            errs.append(f'{n}: no fresh pose')
            continue
        c = min(((i, j) for i in range(4) for j in range(4)),
                key=lambda c: math.hypot(cell_xy(c)[0] - p[0], cell_xy(c)[1] - p[1]))
        d = math.hypot(cell_xy(c)[0] - p[0], cell_xy(c)[1] - p[1])
        if d > SNAP_CM:
            errs.append(f'{n}: {d:.1f} cm from nearest cell {cell_name(c)} (> {SNAP_CM:.0f})')
        if c in used:
            errs.append(f'{n} and {used[c]} both snap to {cell_name(c)}')
        used[c] = n
        out[n] = c
    return out, errs


def schedule(start, laps):
    """[(step, {name: (from_cell, to_cell)})] for every step."""
    outer, inner = rings()
    nxt = {}
    for ring in (outer, inner):
        for a, b in zip(ring, ring[1:] + ring[:1]):
            nxt[a] = b
    cur = dict(start)
    steps = []
    for k in range(1, 12 * laps + 1):
        moving = set(outer) | (set(inner) if k % INNER_EVERY == 0 else set())
        moves = {n: (c, nxt[c]) for n, c in cur.items() if c in moving}
        for n, (_, b) in moves.items():
            cur[n] = b
        steps.append((k, moves))
    return steps, cur


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--dry-run', action='store_true',
                    help='print snap, rings and step schedule; publish nothing')
    ap.add_argument('--laps', type=int, default=1)
    ap.add_argument('--step-timeout', type=float, default=60.0,
                    help='per-step cap (s); on expiry movers get speed 0')
    ap.add_argument('--plan', default=DEFAULT_PLAN,
                    help='roster = keys of "targets" (positions are read live)')
    args = ap.parse_args()
    names = sorted(json.load(open(os.path.expanduser(args.plan)))['targets'])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('ring_rotate')
    fleet = Fleet(node, names, publish=not args.dry_run)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()

    def close_ros():
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        spin.join(timeout=2.0)
    t_end = time.time() + 3.0
    while time.time() < t_end and len(fleet.pose) < len(names):
        time.sleep(0.1)
    time.sleep(0.5)                              # detections + latched offsets

    poses = {n: fleet.get(n) for n in names}
    start, errs = snap(poses)
    steps, final = schedule(start, args.laps)
    report(poses, start, steps, final)
    if errs:
        print('ABORT: snap failed:\n  ' + '\n  '.join(errs))
        close_ros()
        raise SystemExit(1)
    if args.dry_run:
        close_ros()
        return
    try:
        run(fleet, names, steps, args.step_timeout)
    finally:
        close_ros()


def report(poses, start, steps, final):
    outer, inner = rings()
    print(f'poses: {sum(p is not None for p in poses.values())}/{len(poses)} fresh')
    print('snap:')
    for n, c in sorted(start.items(), key=lambda kv: (-kv[1][1], kv[1][0])):
        p, q = poses[n], cell_xy(c)
        print(f'  {n:8} ({p[0]:6.1f},{p[1]:6.1f}) -> {cell_name(c)} ({q[0]:5.1f},{q[1]:5.1f}) '
              f'{math.hypot(q[0] - p[0], q[1] - p[1]):4.1f} cm  '
              f'{"outer" if c in outer else "inner"}')
    who = {c: n for n, c in start.items()}
    for label, ring in (('outer CW ', outer), ('inner CCW', inner)):
        print(f'{label}: ' + ' -> '.join(f'{cell_name(c)}[{who.get(c, "-")}]' for c in ring)
              + ' -> (back)')
    print('\nstep schedule (robot: from -> to, dAngle about centre):')
    for k, moves in steps:
        ring_s = 'outer+inner' if any(a not in outer for a, _ in moves.values()) else 'outer'
        print(f' step {k:2d} [{ring_s}]')
        for n, (a, b) in sorted(moves.items(), key=lambda kv: outer.index(kv[1][0])
                                if kv[1][0] in outer else 100 + inner.index(kv[1][0])):
            da = wrap180(angle(b) - angle(a))
            print(f'    {n:8} {cell_name(a)} -> {cell_name(b)}  {da:+6.1f} deg '
                  f'{"CW " if da < 0 else "CCW"} {"outer" if a in outer else "inner"}')
    # verification
    sweep = {n: 0.0 for n in start}
    count = {n: 0 for n in start}
    for _, moves in steps:
        for n, (a, b) in moves.items():
            sweep[n] += wrap180(angle(b) - angle(a))
            count[n] += 1
    print('\nper-robot totals:')
    ok = True
    for n, c in sorted(start.items()):
        o = c in outer
        good = (final[n] == c and (sweep[n] < 0) == o
                and abs(abs(sweep[n]) - 360.0 * len(steps) / 12) < 1e-6)
        ok &= good
        print(f'  {n:8} {"outer" if o else "inner"} {count[n]:2d} moves, swept {sweep[n]:+7.1f} deg '
              f'({"CW" if sweep[n] < 0 else "CCW"}), ends {cell_name(final[n])} '
              f'(start {cell_name(c)}) {"OK" if good else "FAIL"}')
    print(f'check: outer CW, inner CCW, full lap(s), all back on start cells: '
          f'{"PASS" if ok else "FAIL"}')


def run(fleet, names, steps, step_timeout):
    out = os.path.expanduser(f'~/overhead_field/ring_rotate_{time.strftime("%Y%m%d_%H%M%S")}')
    os.makedirs(out, exist_ok=True)
    log = open(os.path.join(out, 'log.csv'), 'w')
    log.write('t,robot,x,y,speed,cmd_heading,event\n')
    log_lock = threading.Lock()
    stop_ev = threading.Event()               # Ctrl+C
    offset, off_t = {}, {}                    # name -> deg, time of last change

    def row(n, speed='', cmd='', event=''):
        p = fleet.last_known(n) or ('', '')
        with log_lock:
            log.write(f'{time.time():.4f},{n},'
                      f'{p[0] if p[0] == "" else f"{p[0]:.2f}"},'
                      f'{p[1] if p[1] == "" else f"{p[1]:.2f}"},{speed},{cmd},{event}\n')

    def say(n, msg):
        print(f'[{time.strftime("%H:%M:%S")}] {n}: {msg}', flush=True)
        row(n, event=msg.replace(',', ';'))

    def roll(n, speed, heading):
        fleet.roll(n, speed, heading)
        row(n, speed, fleet.last_cmd[n])

    def others_now(n):
        return {m: p for m in names if m != n and (p := fleet.last_known(m)) is not None}

    def acquire_offsets():
        """grid_goto.acquire_offset, for every robot at once."""
        t_cmd = time.time()
        for n in names:
            roll(n, 0, 0)
        time.sleep(2.5)       # node estimator: 1.5 s settle + 20 LED samples
        for n in names:
            o, src = fleet.node_offset(n, since=t_cmd), 'node'
            if o is None:
                h = fleet.heading(n)
                o, src = (offset_from(h, 0), 'led@cmd0') if h is not None else (0.0, 'link-aim(0)')
            offset[n], off_t[n] = o, time.time() - 1.0
            say(n, f'offset {o:.0f} [{src}]')

    def fresh_offset(n):
        o = fleet.node_offset(n, since=off_t[n])
        if o is not None:
            offset[n], off_t[n] = o, time.time()
        return offset[n]

    def drive(n, tgt, name, deadline):
        """grid_goto drive(): one pass. Returns 'ok', 'prox', 'stale', 'dir',
        'timeout' or 'abort' (step deadline / Ctrl+C)."""
        start = fleet.get(n)
        if start is None:
            return 'stale'
        off = fresh_offset(n)
        d = math.hypot(tgt[0] - start[0], tgt[1] - start[1])
        phi = bearing_deg(start, tgt)
        roll(n, 0, field_to_cmd(off, phi))           # face the target first
        if stop_ev.wait(FACE_S):
            return 'abort'
        start = fleet.get(n) or start
        d0 = {m: math.hypot(p[0] - start[0], p[1] - start[1]) for m, p in others_now(n).items()}
        say(n, f'{name} -> ({tgt[0]:.1f},{tgt[1]:.1f}) {d:.0f} cm cmd {fleet.last_cmd[n]}'
               + ('' if d > LONG_CM else ' (short)'))
        roll(n, SPEED, fleet.last_cmd[n])
        t0 = t_aim = time.time()
        win_p, win_phi = start, phi
        t_lim = t0 + max(15.0, d / 15.0 + 5.0)
        while True:
            if stop_ev.wait(0.05) or time.time() > deadline:
                roll(n, 0, fleet.last_cmd[n])
                say(n, f'{name} STOP: step timeout / Ctrl+C')
                return 'abort'
            p = fleet.get(n)
            if p is None:
                roll(n, 0, fleet.last_cmd[n])
                say(n, f'{name} STOP: own pose stale')
                return 'stale'
            row(n, SPEED, fleet.last_cmd[n])
            for m, q in others_now(n).items():
                dd = math.hypot(q[0] - p[0], q[1] - p[1])
                if dd < PROX_STOP_CM and dd < d0.get(m, math.inf) - 0.5:
                    roll(n, 0, fleet.last_cmd[n])
                    say(n, f'{name} STOP: {dd:.1f} cm from {m}')
                    return 'prox'
            rem = math.hypot(tgt[0] - p[0], tgt[1] - p[1])
            moved = math.hypot(p[0] - start[0], p[1] - start[1])
            if should_stop(d, rem, moved):
                roll(n, 0, fleet.last_cmd[n])
                say(n, f'{name} stop rem={rem:.1f} moved={moved:.1f}')
                return 'ok'
            now = time.time()
            if now > t_lim:
                roll(n, 0, fleet.last_cmd[n])
                say(n, f'{name} STOP: timeout rem={rem:.1f}')
                return 'timeout'
            if now - t_aim >= REAIM_S:
                step = math.hypot(p[0] - win_p[0], p[1] - win_p[1])
                if step >= DIR_GUARD_MIN_CM:
                    travel = bearing_deg(win_p, p)
                    err = wrap180(travel - win_phi)
                    if abs(err) > DIR_GUARD_DEG:
                        roll(n, 0, fleet.last_cmd[n])
                        new = offset_from(travel, fleet.last_cmd[n])
                        say(n, f'{name} STOP: travelling {err:+.0f} deg off; '
                               f'offset {off:.0f} -> {new:.0f} (from travel)')
                        offset[n], off_t[n] = new, time.time()
                        return 'dir'
                win_p, t_aim = p, now
                if d > LONG_CM:                  # ring_goto re-aims long moves only
                    win_phi = bearing_deg(p, tgt)
                    cmd = field_to_cmd(off, win_phi)
                    if abs(wrap180(cmd - fleet.last_cmd[n])) > REAIM_DEADBAND:
                        roll(n, SPEED, cmd)

    def move(n, tgt, k, deadline, result):
        """Main pass + up to CORRECTION_PASSES fixes while > TOL_CM off."""
        status = drive(n, tgt, f's{k} main', deadline)
        j = 0
        while status != 'abort' and j < CORRECTION_PASSES:
            if stop_ev.wait(SETTLE_S):
                status = 'abort'
                break
            q = fleet.get(n)
            if q is None or math.hypot(tgt[0] - q[0], tgt[1] - q[1]) <= TOL_CM:
                break
            j += 1
            status = drive(n, tgt, f's{k} fix{j}', deadline)
        result[n] = (status, j)

    threads = []
    try:
        acquire_offsets()
        for k, moves in steps:
            targets = {n: cell_xy(b) for n, (a, b) in moves.items()}
            occupant = {}                            # robot sitting in each target now
            for m, (a, _) in moves.items():
                occupant[a] = m
            for n, (a, b) in moves.items():
                p = fleet.get(n)
                if p is None:
                    raise RuntimeError(f'step {k}: {n} has no fresh pose')
                others = {m: q for m, q in others_now(n).items() if m != occupant.get(b)}
                clr, who = path_clearance(p, targets[n], others)
                if clr < PATH_CLEAR_CM:
                    raise RuntimeError(f'step {k}: {n} path clearance {clr:.1f} cm from {who}')
            print(f'\n=== step {k}/{len(steps)}: {len(moves)} movers ===', flush=True)
            deadline = time.time() + step_timeout
            result = {}
            threads = [threading.Thread(target=move, args=(n, targets[n], k, deadline, result),
                                        daemon=True) for n in moves]
            for t in threads:
                t.start()
            for t in threads:
                while t.is_alive():
                    t.join(timeout=0.2)
            time.sleep(SETTLE_S)                     # last movers' coast
            bad = []
            for n in moves:
                q = fleet.get(n) or fleet.last_known(n)
                e = math.hypot(targets[n][0] - q[0], targets[n][1] - q[1]) if q else math.inf
                st, j = result.get(n, ('?', 0))
                say(n, f'step {k} DONE err {e:.1f} cm [{st}, {j} fix]')
                if e > SNAP_CM:
                    bad.append(f'{n} {e:.1f} cm')
            if bad:
                raise RuntimeError(f'step {k}: off cell > {SNAP_CM:.0f} cm: {bad}')
        print('\nall steps done')
    except KeyboardInterrupt:
        print('\nCtrl+C: stopping every robot', flush=True)
    except RuntimeError as e:
        print(f'\nABORT: {e}; stopping every robot', flush=True)
    finally:
        stop_ev.set()
        for t in threads:                         # they send their own speed 0
            t.join(timeout=1.0)
        for _ in range(3):
            fleet.stop_all()
            time.sleep(0.15)
        for n in names:
            row(n, 0, fleet.last_cmd[n], 'final stop (speed 0) sent')
        with log_lock:
            log.close()
    print(f'log -> {out}/log.csv')


if __name__ == '__main__':
    main()
