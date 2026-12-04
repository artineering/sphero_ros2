#!/usr/bin/env python3
"""Depth/RGB acquisition sources for the Kinect capture node.

Two backends behind one small pull interface (start / on_tick / latest_depth /
latest_rgb / close), so the capture node is source-agnostic:

  FreenectAsyncSource -- real Kinect v1 via libfreenect's ASYNC API. Registers
    BOTH a depth and a video callback, sets DEPTH_MM + VIDEO_RGB modes, starts
    both streams, and pumps process_events() in a background thread. This yields
    genuinely SIMULTANEOUS depth + RGB at ~30 Hz each (the old sync-wrapper
    depth-XOR-video limitation was a property of freenect.sync_*, not the USB 2.0
    bus). Each callback caches the latest frame under a lock, stamped with the
    wall-clock acquisition time.

  SimSource -- synthetic flat arena with N colliding blobs, no hardware. Renders
    a coherent depth+RGB pair per on_tick(). Retains the set_lit()/clear_lit()
    hooks used by the detection unit tests.

Acquisition stamps are time.time() captured when the frame is produced (callback
fire for the Kinect, render for the sim), NOT publish time -- so a future
message_filters ApproximateTimeSynchronizer on the two Image topics pairs frames
by true acquisition instant.
"""

import logging
import threading
import time

import cv2
import numpy as np

from .detection import W, H, Intrinsics, DetectConfig, project

_log = logging.getLogger('kinect_sources')


# --------------------------------------------------------------------------- #
# Real Kinect v1 -- libfreenect ASYNC dual-stream driver
# --------------------------------------------------------------------------- #
class FreenectAsyncSource:
    """Continuous simultaneous depth (DEPTH_MM) + RGB (VIDEO_RGB) at ~30 Hz.

    A background thread owns the device: init -> open -> set both modes -> set
    both callbacks -> start both streams -> loop process_events(). Callbacks copy
    the latest frame (the numpy array handed in aliases libfreenect's internal
    buffer, reused next frame, so a copy is MANDATORY) into a lock-guarded cache
    with a wall-clock acquisition stamp. close() stops the loop and tears the
    device down on the same thread that created it.
    """

    def __init__(self):
        try:
            import freenect  # lazy so sim mode needs no hardware deps
        except ImportError as e:
            raise SystemExit(
                "freenect python bindings not found. Build OpenKinect/libfreenect "
                "with -DBUILD_PYTHON3=ON before using source:=kinect."
            ) from e
        self._fn = freenect
        # FREENECT_DEPTH_MM: registered-to-depth-cam millimetres, 0 = invalid.
        self._depth_fmt = getattr(
            freenect, "DEPTH_MM", getattr(freenect, "DEPTH_REGISTERED", 0))
        self._lock = threading.Lock()
        self._depth = None          # (uint16 HxW, acq_wall_time)
        self._depth_ts = 0.0
        self._rgb = None            # (uint8 HxWx3, acq_wall_time)
        self._rgb_ts = 0.0
        self._stop = threading.Event()
        self._thread = None

    # -- pull interface ---------------------------------------------------- #
    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def on_tick(self):
        """No-op: the freenect thread fills the cache asynchronously."""
        pass

    def latest_depth(self):
        with self._lock:
            return self._depth, self._depth_ts

    def latest_rgb(self):
        with self._lock:
            return self._rgb, self._rgb_ts

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    # -- callbacks (freenect thread) --------------------------------------- #
    def _depth_cb(self, dev, data, timestamp):
        # data aliases libfreenect's buffer -> copy before caching.
        frame = np.array(data, dtype=np.uint16)
        with self._lock:
            self._depth = frame
            self._depth_ts = time.time()

    def _video_cb(self, dev, data, timestamp):
        frame = np.ascontiguousarray(data, dtype=np.uint8)
        if frame is data:              # ascontiguousarray may not copy
            frame = data.copy()
        with self._lock:
            self._rgb = frame
            self._rgb_ts = time.time()

    # -- device loop ------------------------------------------------------- #
    def _run(self):
        fn = self._fn
        ctx = dev = None
        try:
            ctx = fn.init()
            if ctx is None:
                _log.error("freenect_init failed (device plugged in? permissions?)")
                return
            dev = fn.open_device(ctx, 0)
            if dev is None:
                _log.error("freenect open_device(0) failed")
                return
            fn.set_depth_mode(dev, fn.RESOLUTION_MEDIUM, self._depth_fmt)
            fn.set_video_mode(dev, fn.RESOLUTION_MEDIUM, fn.VIDEO_RGB)
            fn.set_depth_callback(dev, self._depth_cb)
            fn.set_video_callback(dev, self._video_cb)
            fn.start_depth(dev)
            fn.start_video(dev)
            while not self._stop.is_set():
                if fn.process_events(ctx) < 0:
                    _log.error("freenect process_events returned <0; stopping")
                    break
        except Exception as e:  # noqa: BLE001 - report + exit the thread cleanly
            _log.error("freenect capture loop error: %s", e)
        finally:
            try:
                if dev is not None:
                    fn.stop_depth(dev)
                    fn.stop_video(dev)
                    fn.close_device(dev)
                if ctx is not None:
                    fn.shutdown(ctx)
            except Exception:  # noqa: BLE001
                pass


# --------------------------------------------------------------------------- #
# Synthetic source (no hardware)
# --------------------------------------------------------------------------- #
class SimSource:
    """Synthetic flat arena with N colliding blobs, plus a matching RGB frame.

    Each blob is a disc; the lit blob (set_lit) is rendered blown-out white so
    registration's brightness-increase lit detection can be exercised without a
    Kinect. on_tick() advances the sim one frame and renders a COHERENT depth+RGB
    pair (same positions) with a shared acquisition stamp.
    """

    def __init__(self, intr, cfg, n_spheres, seed=0, plane=2000.0, noise=6.0,
                 sphere_radius=36.5, probe_rgb=(0, 255, 0)):
        self.intr = intr
        self.cfg = cfg
        self.plane = plane
        self.noise = noise
        self.radius = sphere_radius
        self.probe_rgb = probe_rgb
        self.rng = np.random.default_rng(seed)
        self.bx, self.by = 900.0, 650.0
        self.pos = np.column_stack([
            self.rng.uniform(-self.bx, self.bx, n_spheres),
            self.rng.uniform(-self.by, self.by, n_spheres),
        ])
        self.vel = self.rng.uniform(-22.0, 22.0, (n_spheres, 2))  # mm/frame
        self._lit_index = None
        self._cached_depth = None
        self._cached_rgb = None
        self._cached_stamp = 0.0

    # -- registration test hooks ------------------------------------------- #
    def set_lit(self, index):
        self._lit_index = int(index)

    def clear_lit(self):
        self._lit_index = None

    def _resolve_collisions(self):
        min_d = 2.0 * self.radius
        n = len(self.pos)
        for i in range(n):
            for j in range(i + 1, n):
                d = self.pos[j] - self.pos[i]
                dist = float(np.hypot(d[0], d[1]))
                if dist == 0.0 or dist >= min_d:
                    continue
                normal = d / dist
                overlap = min_d - dist
                self.pos[i] -= normal * (overlap / 2.0)
                self.pos[j] += normal * (overlap / 2.0)
                dv = self.vel[i] - self.vel[j]
                along = float(np.dot(dv, normal))
                if along > 0.0:
                    self.vel[i] -= along * normal
                    self.vel[j] += along * normal

    def baseline(self):
        return np.full((H, W), self.plane, dtype=np.float32)

    def step(self):
        """Advance the sim one frame (positions only) without grabbing depth."""
        self.pos += self.vel
        for k in range(2):
            lim = self.bx if k == 0 else self.by
            over = np.abs(self.pos[:, k]) > lim
            self.pos[over, k] = np.clip(self.pos[over, k], -lim, lim)
            self.vel[over, k] *= -1.0
        self._resolve_collisions()

    def _z(self):
        return self.plane - self.cfg.sphere_height_mm

    def get_depth(self):
        self.step()
        z = self._z()
        depth = np.full((H, W), self.plane, dtype=np.float32)
        rad_px = int(round(self.radius * self.intr.fx / z))
        for X, Y in self.pos:
            u, v = project(X, Y, z, self.intr)
            cv2.circle(depth, (int(round(u)), int(round(v))), rad_px, float(z), -1)
        depth += self.rng.normal(0.0, self.noise, depth.shape).astype(np.float32)
        return depth

    def get_video(self):
        """RGB frame: every blob a DIM disc; the lit blob BLOWN-OUT white."""
        z = self._z()
        rad_px = int(round(self.radius * self.intr.fx / z))
        rgb = np.zeros((H, W, 3), dtype=np.uint8)
        for i, (X, Y) in enumerate(self.pos):
            u, v = project(X, Y, z, self.intr)
            c = (int(round(u)), int(round(v)))
            if self._lit_index is not None and i == self._lit_index:
                cv2.circle(rgb, c, rad_px, (255, 255, 255), -1)
            else:
                cv2.circle(rgb, c, rad_px, (60, 60, 60), -1)
        return rgb

    # -- pull interface ---------------------------------------------------- #
    def start(self):
        pass

    def on_tick(self):
        # depth first (advances positions), then rgb at the SAME positions.
        self._cached_depth = self.get_depth()
        self._cached_rgb = self.get_video()
        self._cached_stamp = time.time()

    def latest_depth(self):
        return self._cached_depth, self._cached_stamp

    def latest_rgb(self):
        return self._cached_rgb, self._cached_stamp

    def close(self):
        pass


# --------------------------------------------------------------------------- #
# Factory
# --------------------------------------------------------------------------- #
def build_source(kind, intr=None, cfg=None, sim_spheres=4, seed=0,
                 probe_rgb=(0, 255, 0), sphere_radius=36.5):
    """Return a source for `kind` ('kinect' | 'sim')."""
    if kind == 'kinect':
        return FreenectAsyncSource()
    if kind == 'sim':
        if intr is None:
            intr = Intrinsics()
        if cfg is None:
            cfg = DetectConfig()
        return SimSource(intr, cfg, sim_spheres, seed,
                         sphere_radius=sphere_radius, probe_rgb=probe_rgb)
    raise SystemExit(f"unknown source '{kind}' (expected 'kinect' or 'sim').")
