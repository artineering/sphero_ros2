"""Hardware-free capture-node smoke test: construct in sim, tick a few times,
assert it publishes well-formed RGB (rgb8) + depth (16UC1) Image messages with
acquisition-time stamps (sync-ready) and the expected geometry.
"""

import pytest

rclpy = pytest.importorskip('rclpy')

from kinect_field_tracking.kinect_capture_node import KinectCaptureNode


def test_capture_node_sim_publishes_rgb_and_depth():
    rclpy.init()
    node = None
    try:
        node = KinectCaptureNode()  # source defaults to sim

        rgb_msgs, depth_msgs = [], []
        node._rgb_pub.publish = lambda m: rgb_msgs.append(m)
        node._depth_pub.publish = lambda m: depth_msgs.append(m)

        for _ in range(3):
            node._tick()

        assert rgb_msgs and depth_msgs

        d = depth_msgs[-1]
        assert d.encoding == '16UC1'
        assert (d.height, d.width) == (480, 640)
        assert d.step == 640 * 2
        assert len(d.data) == 640 * 480 * 2
        assert d.header.frame_id == 'kinect_overhead'
        # acquisition stamp populated (NOT zero) -> sync-ready
        assert d.header.stamp.sec > 0

        r = rgb_msgs[-1]
        assert r.encoding == 'rgb8'
        assert (r.height, r.width) == (480, 640)
        assert r.step == 640 * 3
        assert len(r.data) == 640 * 480 * 3
        assert r.header.frame_id == 'kinect_overhead'
        assert r.header.stamp.sec > 0
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_capture_node_depth_and_rgb_share_acquisition_stamp_in_sim():
    # In sim, on_tick() renders a COHERENT pair; both carry the same acq stamp,
    # so a future ApproximateTimeSynchronizer pairs them exactly.
    rclpy.init()
    node = None
    try:
        node = KinectCaptureNode()
        rgb_msgs, depth_msgs = [], []
        node._rgb_pub.publish = lambda m: rgb_msgs.append(m)
        node._depth_pub.publish = lambda m: depth_msgs.append(m)
        node._tick()
        rs = rgb_msgs[-1].header.stamp
        ds = depth_msgs[-1].header.stamp
        assert rs.sec == ds.sec and rs.nanosec == ds.nanosec
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
