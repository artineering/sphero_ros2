#!/usr/bin/env python3
"""Kinect v1 multi-Sphero tracker (standalone test).

Pipeline:
  depth frame (mm)
    -> background subtraction vs. a saved baseline       (object mask)
    -> connected-component clustering                    (blob centroids)
    -> back-project centroids to the ground plane (mm)   ("reduced" measurements)
    -> greedy nearest-neighbor association + per-track Kalman filter
    -> OpenCV top-down plot (track IDs, trails, velocity arrows)

The reusable, hardware-agnostic pipeline lives in
`aruco_slam.kinect_tracking` (a single source of truth shared with the ROS2
node). This script adds only the OpenCV top-down visualization and the argparse
CLI on top of that module. Run it with the colcon workspace sourced so the
`aruco_slam` package is importable.

Two depth sources:
  * kinect : real Kinect v1 via the `freenect` python bindings (libfreenect).
  * sim    : synthetic flat arena + N moving blobs, so the subtraction /
             clustering / association / Kalman logic can be validated with no
             hardware attached.

Usage
-----
  # 1. With the real Kinect, capture an EMPTY arena to build the baseline:
  python3 scripts/kinect_sphero_tracker.py capture --mode kinect --out baseline.npy

  # 2. Track moving Spheros against that baseline:
  python3 scripts/kinect_sphero_tracker.py track --mode kinect --baseline baseline.npy

  # No hardware yet? Validate the whole chain in simulation:
  python3 scripts/kinect_sphero_tracker.py track --mode sim --sim-spheres 4

  # Headless logic smoke-test (no display window):
  python3 scripts/kinect_sphero_tracker.py track --mode sim --sim-spheres 4 \
          --headless --max-frames 90

Press 'q' to quit the display window.

Notes
-----
* Glossy Sphero shells often return NO depth (holes) to the Kinect rather than a
  closer surface, so the object mask also flags pixels that were valid floor in
  the baseline but are invalid now (--include-holes, on by default).
* Default depth intrinsics are the canonical Kinect v1 values (Burrus); override
  with --fx/--fy/--cx/--cy if you calibrate your unit.
"""

import argparse
import time

import cv2
import numpy as np

from aruco_slam.kinect_tracking import (
    Config,
    FreenectSource,
    Intrinsics,
    SimSource,
    Track,
    Tracker,
    W,
    H,
    capture_baseline,
    detect_blobs,
)


# --------------------------------------------------------------------------- #
# Visualization (script-only; the ROS2 node is headless and does not use this)
# --------------------------------------------------------------------------- #
def _color_for(track_id):
    hsv = np.uint8([[[(track_id * 47) % 180, 220, 255]]])
    b, g, r = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0]
    return int(b), int(g), int(r)


def _world_to_canvas(x, y, cfg):
    px = int((x - cfg.x_min) / (cfg.x_max - cfg.x_min) * cfg.canvas_w)
    py = int((y - cfg.y_min) / (cfg.y_max - cfg.y_min) * cfg.canvas_h)
    return px, py


def draw_topdown(tracks, measurements, cfg, frame_idx):
    canvas = np.full((cfg.canvas_h, cfg.canvas_w, 3), 24, dtype=np.uint8)
    # grid every 200 mm
    for gx in range(int(cfg.x_min), int(cfg.x_max) + 1, 200):
        px, _ = _world_to_canvas(gx, 0, cfg)
        cv2.line(canvas, (px, 0), (px, cfg.canvas_h), (40, 40, 40), 1)
    for gy in range(int(cfg.y_min), int(cfg.y_max) + 1, 200):
        _, py = _world_to_canvas(0, gy, cfg)
        cv2.line(canvas, (0, py), (cfg.canvas_w, py), (40, 40, 40), 1)

    for (X, Y) in measurements:
        px, py = _world_to_canvas(X, Y, cfg)
        cv2.circle(canvas, (px, py), 3, (120, 120, 120), -1)

    confirmed = 0
    for t in tracks:
        if not t.confirmed:
            continue
        confirmed += 1
        color = _color_for(t.id)
        pts = [(_world_to_canvas(x, y, cfg)) for (x, y) in t.trail]
        for a, b in zip(pts[:-1], pts[1:]):
            cv2.line(canvas, a, b, color, 1)
        p = t.kf.pos
        px, py = _world_to_canvas(p[0], p[1], cfg)
        cv2.circle(canvas, (px, py), 8, color, 2)
        cv2.putText(canvas, str(t.id), (px + 10, py - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        vx, vy = t.kf.vel
        tip = _world_to_canvas(p[0] + vx * 6, p[1] + vy * 6, cfg)
        cv2.arrowedLine(canvas, (px, py), tip, color, 1, tipLength=0.3)

    cv2.putText(canvas, f"frame {frame_idx}  meas {len(measurements)}  tracks {confirmed}",
                (8, cfg.canvas_h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (200, 200, 200), 1, cv2.LINE_AA)
    return canvas


# --------------------------------------------------------------------------- #
# Commands
# --------------------------------------------------------------------------- #
def make_source(args, intr, cfg):
    if args.mode == "kinect":
        return FreenectSource()
    return SimSource(intr, cfg, args.sim_spheres, args.seed)


def cmd_capture(args):
    intr = intr_from_args(args)
    cfg = Config()
    source = make_source(args, intr, cfg)
    print(f"[capture] averaging {args.frames} empty-arena frames ({args.mode})...")
    base = capture_baseline(source, args.frames)
    np.save(args.out, base)
    valid = int((base > 0).sum())
    print(f"[capture] saved baseline -> {args.out}  ({valid}/{H * W} valid px)")
    source.close()


def cmd_track(args):
    intr = intr_from_args(args)
    cfg = Config()
    if args.max_age is not None:
        cfg.max_age = args.max_age
    if args.gate is not None:
        cfg.gate = args.gate
    if args.min_hits is not None:
        cfg.min_hits = args.min_hits
    if args.height_min is not None:
        cfg.height_min = args.height_min
    if args.min_area is not None:
        cfg.min_area = args.min_area
    if args.no_include_holes:
        cfg.include_holes = False

    if args.mode == "kinect" and not args.baseline:
        raise SystemExit("kinect mode requires --baseline (run the 'capture' command first)")

    source = make_source(args, intr, cfg)
    if args.baseline:
        baseline = np.load(args.baseline).astype(np.float32)
        print(f"[track] loaded baseline {args.baseline}")
    else:  # sim mode without an explicit baseline
        baseline = source.baseline()
        print("[track] using synthetic flat baseline")

    writer = None
    if args.save_video:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(args.save_video, fourcc, 30.0,
                                 (cfg.canvas_w, cfg.canvas_h))
        if not writer.isOpened():
            raise SystemExit(f"could not open video writer for {args.save_video}")
        print(f"[track] recording top-down view -> {args.save_video}")

    # we need to render the canvas if showing a window OR saving a video
    render = (not args.headless) or writer is not None

    tracker = Tracker(cfg)
    frame = 0
    try:
        while True:
            depth = source.get_depth()
            measurements, mask = detect_blobs(depth, baseline, intr, cfg)
            tracks = tracker.step(measurements)
            confirmed = [t for t in tracks if t.confirmed]

            if frame % 15 == 0:
                ids = sorted(t.id for t in confirmed)
                print(f"[frame {frame:4d}] meas={len(measurements)} "
                      f"confirmed_tracks={len(confirmed)} ids={ids}")

            if render:
                canvas = draw_topdown(tracks, measurements, cfg, frame)
                if writer is not None:
                    writer.write(canvas)
                if not args.headless:
                    cv2.imshow("sphero tracker (top-down)", canvas)
                    if args.show_mask:
                        cv2.imshow("object mask", mask)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break

            frame += 1
            if args.max_frames and frame >= args.max_frames:
                break
            if args.mode == "sim" and not args.headless:
                time.sleep(0.03)
    finally:
        source.close()
        if writer is not None:
            writer.release()
        if not args.headless:
            cv2.destroyAllWindows()

    print(f"[track] done: {frame} frames, {len(tracker.tracks)} live tracks, "
          f"{Track._next_id} tracks ever created")


def intr_from_args(args):
    return Intrinsics(fx=args.fx, fy=args.fy, cx=args.cx, cy=args.cy)


def build_parser():
    p = argparse.ArgumentParser(description="Kinect v1 multi-Sphero tracker (standalone test)")
    sub = p.add_subparsers(dest="command", required=True)

    def add_common(sp):
        sp.add_argument("--mode", choices=["kinect", "sim"], default="sim")
        sp.add_argument("--sim-spheres", type=int, default=4)
        sp.add_argument("--seed", type=int, default=0)
        sp.add_argument("--fx", type=float, default=594.21)
        sp.add_argument("--fy", type=float, default=591.04)
        sp.add_argument("--cx", type=float, default=339.31)
        sp.add_argument("--cy", type=float, default=242.74)

    cap = sub.add_parser("capture", help="capture an empty-arena baseline")
    add_common(cap)
    cap.add_argument("--frames", type=int, default=30)
    cap.add_argument("--out", default="baseline.npy")
    cap.set_defaults(func=cmd_capture)

    trk = sub.add_parser("track", help="track moving Spheros against a baseline")
    add_common(trk)
    trk.add_argument("--baseline", default=None, help="baseline .npy (required for kinect mode)")
    trk.add_argument("--headless", action="store_true", help="no display, print stats")
    trk.add_argument("--show-mask", action="store_true", help="also show the object mask window")
    trk.add_argument("--save-video", default=None,
                     help="record the top-down view to this mp4 (works headless)")
    trk.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = run forever)")
    # tracking tunables (override Config defaults)
    trk.add_argument("--max-age", type=int, default=None,
                     help="frames a track coasts without a measurement (default 8)")
    trk.add_argument("--gate", type=float, default=None,
                     help="max association distance in mm (default 220)")
    trk.add_argument("--min-hits", type=int, default=None,
                     help="frames before a track is confirmed (default 3)")
    # detector tunables (override Config defaults)
    trk.add_argument("--height-min", type=float, default=None,
                     help="min mm above floor to count as object (default 25)")
    trk.add_argument("--min-area", type=int, default=None,
                     help="min blob area in px (default 40)")
    trk.add_argument("--no-include-holes", action="store_true",
                     help="don't treat baseline-valid/now-invalid pixels as object")
    trk.set_defaults(func=cmd_track)
    return p


def main():
    args = build_parser().parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
