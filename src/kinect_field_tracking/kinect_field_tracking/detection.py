#!/usr/bin/env python3
"""Kinect v1 depth detection primitives (ported, self-contained).

PORTED BY COPY from the deprecated aruco_slam/kinect_tracking.py. No runtime
dependency on aruco_slam. Contains the validated depth-geometry helpers
(Intrinsics, back-project/project), the empty-arena foreground detector
(detect_blobs against a per-pixel heightmap baseline), and the per-pixel
heightmap averaging routine.

This module is PURE (no hardware, no ROS): acquisition sources live in
sources.py, which feeds these functions the depth/RGB frames to operate on.
"""

from dataclasses import dataclass

import cv2
import numpy as np

W, H = 640, 480  # Kinect v1 depth resolution


# --------------------------------------------------------------------------- #
# Geometry
# --------------------------------------------------------------------------- #
@dataclass
class Intrinsics:
    fx: float = 594.21
    fy: float = 591.04
    cx: float = 339.31
    cy: float = 242.74


def backproject(u, v, z, intr):
    """Pixel (u,v) at depth z (mm) -> camera-frame (X, Y, Z) in mm."""
    X = (u - intr.cx) * z / intr.fx
    Y = (v - intr.cy) * z / intr.fy
    return X, Y, z


def project(X, Y, z, intr):
    """Camera-frame (X,Y,z) mm -> pixel (u, v)."""
    u = X * intr.fx / z + intr.cx
    v = Y * intr.fy / z + intr.cy
    return u, v


# --------------------------------------------------------------------------- #
# Detection config (foreground segmentation + blob filtering)
# --------------------------------------------------------------------------- #
@dataclass
class DetectConfig:
    # foreground vs. per-pixel heightmap baseline (mm)
    fg_threshold_mm: float = 25.0   # |baseline - live| > this => foreground
    fg_height_max_mm: float = 300.0
    include_holes: bool = True
    sphere_height_mm: float = 73.0  # ball diameter, fallback depth for all-hole blobs
    # depth smoothing for SEGMENTATION ONLY (masked Gaussian; <=1 disables).
    # Collapses the subtraction speckle band; the solid 73mm ball survives, only
    # isolated speckle dies. Blob z is still taken from RAW depth (see detect_blobs).
    smooth_ksize: int = 25
    # blob filtering (pixels)
    min_area: int = 40
    max_area: int = 6000


# --------------------------------------------------------------------------- #
# Masked (normalized) depth smoothing -- ignores invalid (0) pixels
# --------------------------------------------------------------------------- #
def masked_blur(depth, ksize):
    """Normalized Gaussian blur that ignores invalid (0) depth pixels.

    out = GaussianBlur(depth*valid) / GaussianBlur(valid); out[depth<=0] = 0.
    Zeros (invalid returns) do not bleed into valid regions. ksize is forced odd;
    ksize <= 1 returns the input unchanged.
    """
    k = int(ksize)
    if k <= 1:
        return depth
    if k % 2 == 0:
        k += 1
    valid = (depth > 0).astype(np.float32)
    d = depth.astype(np.float32) * valid
    num = cv2.GaussianBlur(d, (k, k), 0)
    den = cv2.GaussianBlur(valid, (k, k), 0)
    out = np.zeros_like(d)
    nz = den > 1e-6
    out[nz] = num[nz] / den[nz]
    out[depth <= 0] = 0.0
    return out


# --------------------------------------------------------------------------- #
# Detection: heightmap subtraction -> blob centroids (camera-frame mm)
# --------------------------------------------------------------------------- #
def detect_blobs(live, baseline, intr, cfg, baseline_smooth=None):
    """Foreground blobs vs. a per-pixel empty-arena depth heightmap.

    The camera is not guaranteed perfectly overhead, so the empty-arena ground
    depth varies per pixel; `baseline` is a per-pixel heightmap (NOT a scalar).
    A pixel is foreground when its depth differs from the heightmap by more than
    fg_threshold_mm (object closer than the floor), or, for glossy shells, when
    a previously-valid floor pixel now returns no depth (a hole).

    Returns (measurements, mask):
      measurements : list of (X_mm, Y_mm, Z_mm, u, v) per accepted blob, where
                     (X,Y,Z) is the back-projected camera-frame centroid and
                     (u,v) its pixel. The pixel + Z are needed downstream for the
                     contact-point radius offset and RGB sampling.
      mask         : uint8 foreground mask (diagnostics).

    Depth smoothing (cfg.smooth_ksize > 1) masked-blurs baseline + live to build
    the SEGMENTATION mask only; blob z is taken from the RAW `live` depth so the
    blur never biases position. Pass `baseline_smooth` (pre-blurred baseline) to
    avoid re-blurring the fixed baseline every call.
    """
    k = int(getattr(cfg, 'smooth_ksize', 1))
    if k > 1:
        seg_live = masked_blur(live, k)
        seg_base = baseline_smooth if baseline_smooth is not None else masked_blur(baseline, k)
    else:
        seg_live = live
        seg_base = baseline

    valid_bg = seg_base > 0
    diff = seg_base - seg_live  # positive => object is closer than the floor
    closer = (valid_bg & (seg_live > 0)
              & (diff > cfg.fg_threshold_mm) & (diff < cfg.fg_height_max_mm))
    if cfg.include_holes:
        holes = valid_bg & (seg_live <= 0)  # glossy ball: floor return disappears
        mask = (closer | holes)
    else:
        mask = closer
    mask = mask.astype(np.uint8) * 255

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.dilate(mask, kernel, iterations=1)

    n, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    measurements = []
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < cfg.min_area or area > cfg.max_area:
            continue
        u, v = centroids[i]
        comp = labels == i
        # z from RAW live depth within the component (smoothing must NOT bias position)
        zs = live[comp]
        zs = zs[zs > 0]
        if zs.size:
            z = float(np.median(zs))
        else:  # all-holes blob: fall back to floor depth minus a ball
            z = float(baseline[int(round(v)), int(round(u))]) - cfg.sphere_height_mm
        if z <= 0:
            continue
        X, Y, _ = backproject(u, v, z, intr)
        measurements.append((X, Y, z, float(u), float(v)))
    return measurements, mask


# --------------------------------------------------------------------------- #
# Baseline (empty-arena per-pixel heightmap) capture
# --------------------------------------------------------------------------- #
def capture_heightmap(frames):
    """Average an iterable of depth frames into a per-pixel heightmap.

    Per-pixel mean over valid (>0) returns; pixels that were never valid stay 0
    (treated as no-baseline by detect_blobs). Pure: the caller supplies the
    frames (e.g. gathered from the depth topic), this only averages them.
    """
    acc = np.zeros((H, W), dtype=np.float64)
    cnt = np.zeros((H, W), dtype=np.float64)
    for d in frames:
        d = np.asarray(d, dtype=np.float32)
        valid = d > 0
        acc[valid] += d[valid]
        cnt[valid] += 1
    base = np.zeros((H, W), dtype=np.float32)
    nz = cnt > 0
    base[nz] = (acc[nz] / cnt[nz]).astype(np.float32)
    return base


def average_depth(frames):
    """Robust averaged single depth frame (per-pixel mean over valid returns).

    Used by field calibration to fit the ground plane on a clean depth image.
    """
    return capture_heightmap(frames)
