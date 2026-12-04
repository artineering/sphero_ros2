#!/usr/bin/env python3
"""Live blob-detection probe for the Kinect field tracker (post-split).

Verifies `detect_blobs` against real hardware WITHOUT touching the Kinect: it
subscribes to the capture node's depth topic (the same frames the tracker sees)
and runs the identical detection the tracker's 10 Hz tick runs, so blob counts
and positions here match what the tracker locks onto.

This REPLACES the refactor-broken scripts/depth_debug.py,
scripts/depth_smooth_test.py and scripts/green_capture_test.py, which imported
the removed synchronous FreenectSource and opened the device directly (that would
now collide with the running capture node). Those files are left in place but are
dead; prefer this probe.

Run (workspace sourced so kinect_field_tracking is importable), ALONGSIDE the
live capture node:

    python3 scripts/detection_probe.py
    # or a custom heightmap / topic:
    python3 scripts/detection_probe.py --heightmap ~/kinect_field/kinect_heightmap.npy

Console (throttled ~2 Hz): frame count, blob count, per-blob (X,Y,Z,u,v) in mm/px.
With 4 Spheros in the arena expect ~4 blobs. Also publishes an annotated
/detection_probe/debug_image (rgb8) to view in Foxglove next to the depth panel.
"""

import argparse
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

# Installed package helpers -- reused so results match the tracker exactly.
from kinect_field_tracking.detection import (
    Intrinsics, DetectConfig, detect_blobs, masked_blur, capture_heightmap,
)
from kinect_field_tracking.calibration import load_heightmap  # NB: in calibration.py

DEFAULT_HEIGHTMAP = '/home/svaghela/kinect_field/kinect_heightmap.npy'
DEFAULT_DEPTH_TOPIC = '/kinect_capture_node/depth/image_raw'


def _tracker_defaults():
    """Intrinsics + DetectConfig mirroring the field_tracker_node config block.

    Keep these in sync with config/kinect_field_tracking.yaml so the probe sees
    what the tracker sees. sphere_height_mm = 2 * sphere_radius_mm (as the node
    builds it).
    """
    intr = Intrinsics(fx=594.21, fy=591.04, cx=339.31, cy=242.74)
    dcfg = DetectConfig(
        fg_threshold_mm=25.0,
        fg_height_max_mm=300.0,
        include_holes=True,
        min_area=40,
        max_area=6000,
        sphere_height_mm=2.0 * 36.5,   # sphere_radius_mm=36.5
        smooth_ksize=35,               # field_tracker_node config value
    )
    return intr, dcfg


class DetectionProbe(Node):

    def __init__(self, heightmap, depth_topic, avg_frames=5, print_hz=2.0):
        super().__init__('detection_probe')
        self._intr, self._dcfg = _tracker_defaults()
        self._heightmap = heightmap
        self._avg_frames = max(1, int(avg_frames))
        self._depth_buf = deque(maxlen=self._avg_frames)
        # Pre-blur the fixed heightmap once (as the tracker caches it).
        self._heightmap_smooth = (
            masked_blur(heightmap, self._dcfg.smooth_ksize)
            if self._dcfg.smooth_ksize > 1 else None)

        self._frame = 0
        self._print_dt = 1.0 / print_hz
        self._last_print = 0.0

        self._debug_pub = self.create_publisher(
            Image, '/detection_probe/debug_image', 10)
        self.create_subscription(
            Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        self.get_logger().info(
            f"detection_probe up: depth={depth_topic} avg_frames={self._avg_frames} "
            f"heightmap=({int((heightmap > 0).sum())} valid px); "
            f"debug on /detection_probe/debug_image")

    def _on_depth(self, msg: Image):
        if msg.encoding not in ('16UC1', 'mono16'):
            self.get_logger().warning(
                f"unexpected depth encoding '{msg.encoding}' (want 16UC1)")
            return
        # Decode EXACTLY as field_tracker_node._on_depth does.
        frame = np.frombuffer(msg.data, dtype='<u2').reshape(
            msg.height, msg.width).astype(np.float32)
        self._depth_buf.append(frame)
        self._frame += 1

        # N-frame per-pixel valid-mean, mirroring the tracker tick (denoise +
        # less flicker). Single latest until the buffer fills / when avg=1.
        if self._avg_frames <= 1 or len(self._depth_buf) < self._avg_frames:
            depth = frame
        else:
            depth = capture_heightmap(list(self._depth_buf))

        # Same call the tracker's tick makes.
        meas, mask = detect_blobs(
            depth, self._heightmap, self._intr, self._dcfg,
            baseline_smooth=self._heightmap_smooth)

        now = time.monotonic()
        if now - self._last_print >= self._print_dt:
            self._last_print = now
            self.get_logger().info(f"frame {self._frame}: {len(meas)} blob(s)")
            for i, (X, Y, Z, u, v) in enumerate(meas):
                self.get_logger().info(
                    f"  blob {i}: X={X:7.1f} Y={Y:7.1f} Z={Z:7.1f} mm  "
                    f"u={u:6.1f} v={v:6.1f}")

        self._publish_debug(depth, mask, meas)

    def _publish_debug(self, depth, mask, meas):
        # Normalized depth-diff (baseline - live) as a colour heatmap, mask edges
        # overlaid white, each blob marked with its index + Z.
        diff = self._heightmap - depth
        diff = np.clip(diff, 0.0, self._dcfg.fg_height_max_mm)
        norm = (diff / self._dcfg.fg_height_max_mm * 255.0).astype(np.uint8)
        vis = cv2.applyColorMap(norm, cv2.COLORMAP_JET)   # BGR
        vis[mask > 0] = (255, 255, 255)                    # foreground mask white

        for i, (_X, _Y, Z, u, v) in enumerate(meas):
            c = (int(round(u)), int(round(v)))
            cv2.circle(vis, c, 6, (0, 0, 0), 2)
            cv2.putText(vis, f"{i}:{Z:.0f}", (c[0] + 8, c[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
        cv2.putText(vis, f"frame {self._frame}  blobs {len(meas)}",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)

        rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'kinect_overhead'
        out.height = h
        out.width = w
        out.encoding = 'rgb8'
        out.is_bigendian = 0
        out.step = w * 3
        out.data = np.ascontiguousarray(rgb, dtype=np.uint8).tobytes()
        self._debug_pub.publish(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--heightmap', default=DEFAULT_HEIGHTMAP,
                    help=f'baseline heightmap .npy (default {DEFAULT_HEIGHTMAP})')
    ap.add_argument('--depth-topic', default=DEFAULT_DEPTH_TOPIC,
                    help=f'depth topic (default {DEFAULT_DEPTH_TOPIC})')
    ap.add_argument('--avg-frames', type=int, default=5,
                    help='N-frame per-pixel valid-mean depth averaging (default 5; '
                         '1 disables). Match the tracker to compare live.')
    args = ap.parse_args()

    if not os.path.exists(args.heightmap):
        raise SystemExit(
            f"heightmap not found: {args.heightmap}\n"
            f"Capture one first via the tracker's ~/capture_baseline service, "
            f"or pass --heightmap <path>.")
    heightmap = load_heightmap(args.heightmap)

    rclpy.init()
    node = DetectionProbe(heightmap, args.depth_topic, avg_frames=args.avg_frames)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
