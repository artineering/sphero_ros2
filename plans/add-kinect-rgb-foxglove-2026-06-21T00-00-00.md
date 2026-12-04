# Kinect v1 RGB Publisher + Foxglove Bridge (arena-setup view-only)

**Created:** 2026-06-21T00:00:00
**Status:** Pending Approval

## Task Description
Add a standalone ROS2 node that publishes the Kinect v1 RGB camera stream as a
`sensor_msgs/Image` topic, and stand up the Foxglove Bridge so the user can view
the live feed in Foxglove Studio to position arena boundaries. Scope is VIEW
ONLY: RGB only, no depth, no boundary capture/feedback.

## Analysis
- `aruco_slam` already declares `sensor_msgs` and `cv_bridge` in package.xml, so
  no new ROS deps are strictly required. I will fill the Image message directly
  (no cv_bridge import) to keep it dependency-light and avoid a cv_bridge import.
- `FreenectSource` in `kinect_tracking.py` already wraps the libfreenect sync
  device. It only grabs depth today. I will add a `get_video()` method using
  `freenect.sync_get_video()` (default format = VIDEO_RGB, confirmed available),
  returning an HxWx3 uint8 RGB array. Depth behavior stays unchanged.
- libfreenect sync API uses one shared global context: this RGB node must run
  ALONE during arena setup, never simultaneously with the tracker node. This
  will be stated in the node docstring and the launch file comments.
- foxglove_bridge (ros-rolling-foxglove-bridge 3.2.6) is ALREADY installed. No
  apt install needed. It serves a WebSocket on ws://<host>:8765.
- Match conventions from `kinect_tracker_node.py`: parameter declarations,
  `frame_id='kinect_overhead'`, `publish_rate_hz=30.0`, fatal-on-no-camera
  behavior (`_fatal` -> log fatal, shutdown, SystemExit), `destroy_node` closes
  the source.

## Detailed Plan

### Step 1: Add RGB grab to FreenectSource (shared module)
- File: `src/aruco_slam/aruco_slam/kinect_tracking.py`
- Action: Add a `get_video()` method to `FreenectSource` that calls
  `self._fn.sync_get_video()` and returns the frame as a contiguous uint8 HxWx3
  RGB array. Reuse the existing lazy freenect handle. Do not touch `get_depth`,
  `close`, or `SimSource`.
- Expected outcome: `FreenectSource().get_video()` returns a 480x640x3 uint8
  RGB array.

### Step 2: New node kinect_rgb_node.py
- File (new): `src/aruco_slam/aruco_slam/kinect_rgb_node.py`
- Action: A `rclpy` node `kinect_rgb_node` that:
  - Declares params: `publish_rate_hz` (30.0), `frame_id` ('kinect_overhead'),
    `topic` ('/kinect/image_raw').
  - Constructs `FreenectSource()`; on failure (missing bindings / no device)
    logs `[FATAL]`, shuts down rclpy cleanly, raises SystemExit (mirrors the
    tracker's `_fatal`).
  - On a timer at `publish_rate_hz`, grabs a frame and publishes a
    `sensor_msgs/Image` (encoding `rgb8`, 640x480, header.stamp + frame_id),
    filling fields directly from the numpy array's bytes (no cv_bridge).
  - Handles the known cold-start stall: do a warm-up grab in `__init__` so the
    first (possibly blocking) frame happens at startup, not in the timer, and a
    transient grab failure in the timer logs a warning and skips that tick
    rather than crashing.
- Expected outcome: node publishes real rgb8 frames at ~30 Hz.

### Step 3: Topic name
- Chosen topic: `/kinect/image_raw` (configurable via the `topic` param).

### Step 4: Launch file + config + wiring
- File (new): `src/aruco_slam/launch/kinect_rgb.launch.py` — brings up
  `kinect_rgb_node` standalone with the config yaml. Header comment states the
  device-contention constraint (run ALONE, not with the tracker node).
- File (new): `src/aruco_slam/config/kinect_rgb.yaml` — `publish_rate_hz`,
  `frame_id`, `topic`.
- File: `src/aruco_slam/setup.py` — add entry point
  `kinect_rgb_node = aruco_slam.kinect_rgb_node:main`.
- File: `src/aruco_slam/package.xml` — no change needed (sensor_msgs already
  declared). Confirm only.
- Expected outcome: `ros2 launch aruco_slam kinect_rgb.launch.py` runs the node.

### Step 5: Foxglove Bridge
- foxglove_bridge already installed (verified). No apt action. Document that it
  needs the network up and is launched via `ros2 launch foxglove_bridge
  foxglove_bridge_launch.xml`. Serves ws://<host>:8765.

## Expected Outcomes
- New RGB node publishing `/kinect/image_raw` (rgb8, 640x480) at ~30 Hz.
- FreenectSource gains a reusable `get_video()`; depth unchanged.
- foxglove_bridge confirmed up on :8765.
- Clear run + Foxglove-connect instructions.

## Potential Risks & Considerations
- Device contention: must never run alongside the tracker node. Documented in
  docstring + launch comments.
- Cold-start first-frame stall: mitigated by a startup warm-up grab; verification
  device calls wrapped in a hard timeout so a stall can't hang the session.
- rgb8 byte layout: freenect returns RGB row-major, contiguous; step = width*3.

## Testing Plan
- `colcon build --packages-select aruco_slam` succeeds.
- Run node; `ros2 topic hz /kinect/image_raw` ~30 Hz.
- `ros2 topic echo --no-arr /kinect/image_raw` shows 640x480 rgb8 + populated header.
- Launch foxglove_bridge briefly; confirm :8765 listening.
- All device/topic probes wrapped in `timeout` so a cold-start stall can't hang.

## Approval Status
- [ ] Waiting for user approval
- [ ] Approved
- [ ] Executed
