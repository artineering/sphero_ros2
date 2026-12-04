#!/usr/bin/env python3
"""Kinect v1 capture/driver node: the ONLY process that touches the hardware.

Owns the Kinect exclusively and publishes simultaneous RGB + depth at a constant
rate (~30 Hz) using libfreenect's async dual-stream API (via sources.py). Every
downstream consumer (the field tracker) subscribes to these topics instead of
grabbing frames itself, so the tracker is fully hardware/sim-agnostic.

Topics (sensor-data QoS):
  ~/rgb/image_raw    sensor_msgs/Image  rgb8    640x480
  ~/depth/image_raw  sensor_msgs/Image  16UC1   640x480 (millimetres, 0=invalid)

Both carry frame_id 'kinect_overhead' and an ACQUISITION-time header stamp (the
wall-clock instant the frame was produced, not publish time), so a future
message_filters ApproximateTimeSynchronizer on the two topics pairs frames
correctly. source:=sim publishes the SAME topics from a synthetic arena.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image

from .detection import Intrinsics, DetectConfig
from .sources import build_source


def _stamp_from_wall(t):
    """Wall-clock seconds (float) -> builtin_interfaces/Time (acquisition stamp)."""
    msg = Time()
    if t and t > 0:
        sec = int(t)
        msg.sec = sec
        msg.nanosec = int(round((t - sec) * 1e9))
    return msg


class KinectCaptureNode(Node):

    def __init__(self):
        super().__init__('kinect_capture_node')
        self.declare_parameter('source', 'sim')          # 'kinect' | 'sim'
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('depth_frame_id', 'kinect_overhead')
        self.declare_parameter('rgb_frame_id', 'kinect_overhead')
        # depth intrinsics (needed only for sim blob projection)
        self.declare_parameter('fx', 594.21)
        self.declare_parameter('fy', 591.04)
        self.declare_parameter('cx', 339.31)
        self.declare_parameter('cy', 242.74)
        self.declare_parameter('sphere_radius_mm', 36.5)
        # sim
        self.declare_parameter('sim_spheres', 4)
        self.declare_parameter('seed', 0)
        self.declare_parameter('probe_red', 0)
        self.declare_parameter('probe_green', 255)
        self.declare_parameter('probe_blue', 0)

        gp = self.get_parameter
        self._source_kind = gp('source').value
        rate = float(gp('publish_rate_hz').value)
        self._depth_frame_id = gp('depth_frame_id').value
        self._rgb_frame_id = gp('rgb_frame_id').value
        radius = float(gp('sphere_radius_mm').value)

        intr = Intrinsics(fx=float(gp('fx').value), fy=float(gp('fy').value),
                          cx=float(gp('cx').value), cy=float(gp('cy').value))
        cfg = DetectConfig(sphere_height_mm=2.0 * radius)
        probe_rgb = (int(gp('probe_red').value), int(gp('probe_green').value),
                     int(gp('probe_blue').value))

        try:
            self._source = build_source(
                self._source_kind, intr=intr, cfg=cfg,
                sim_spheres=int(gp('sim_spheres').value),
                seed=int(gp('seed').value), probe_rgb=probe_rgb,
                sphere_radius=radius)
        except SystemExit as e:
            self.get_logger().fatal(str(e))
            raise
        self._source.start()

        self._rgb_pub = self.create_publisher(
            Image, '~/rgb/image_raw', qos_profile_sensor_data)
        self._depth_pub = self.create_publisher(
            Image, '~/depth/image_raw', qos_profile_sensor_data)

        self._timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f"kinect_capture_node up: source={self._source_kind} "
            f"rate={rate:.1f}Hz -> ~/rgb/image_raw + ~/depth/image_raw")

    def _tick(self):
        self._source.on_tick()
        depth, dts = self._source.latest_depth()
        if depth is not None:
            self._publish_depth(depth, dts)
        rgb, rts = self._source.latest_rgb()
        if rgb is not None:
            self._publish_rgb(rgb, rts)

    def _publish_depth(self, depth, acq_wall):
        d = np.clip(depth, 0, 65535).astype('<u2')
        h, w = d.shape
        msg = Image()
        msg.header.stamp = _stamp_from_wall(acq_wall)
        msg.header.frame_id = self._depth_frame_id
        msg.height = int(h)
        msg.width = int(w)
        msg.encoding = '16UC1'
        msg.is_bigendian = 0
        msg.step = int(w) * 2
        msg.data = d.tobytes()
        self._depth_pub.publish(msg)

    def _publish_rgb(self, rgb, acq_wall):
        frame = np.ascontiguousarray(rgb, dtype=np.uint8)
        h, w = frame.shape[:2]
        msg = Image()
        msg.header.stamp = _stamp_from_wall(acq_wall)
        msg.header.frame_id = self._rgb_frame_id
        msg.height = int(h)
        msg.width = int(w)
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = int(w) * 3
        msg.data = frame.tobytes()
        self._rgb_pub.publish(msg)

    def destroy_node(self):
        try:
            if getattr(self, '_source', None) is not None:
                self._source.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = KinectCaptureNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
