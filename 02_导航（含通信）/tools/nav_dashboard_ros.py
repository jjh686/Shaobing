#!/usr/bin/env python3
"""Read-only ROS 2 feed for the live navigation dashboard.

Subscribes to the topics published by pb_real_nav (map_server, Nav2 costmaps,
planner, controller action and TF) and never creates a publisher, sends a goal,
requests enable, or changes any navigation state.
"""

from __future__ import annotations

import math
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

from nav_dashboard_core import DashboardState, GridLayer


def _quat_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _norm_frame(frame_id: str) -> str:
    return (frame_id or "").strip().lstrip("/")


class RosFeed:
    mode = "ros"

    def __init__(self, state: DashboardState, args) -> None:
        self.state = state
        self._fixed_frame = _norm_frame(args.fixed_frame) or "map"
        self._base_frame = _norm_frame(args.base_frame) or "base_footprint"
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._warn_last: dict[str, float] = {}
        self._node = None
        self._listener = None
        self._started = False
        self._closed = False

        rclpy.init()
        try:
            node = rclpy.create_node("sentry_nav_dashboard")
            self._node = node
            self._buffer = Buffer()
            self._listener = TransformListener(self._buffer, node)

            # Static map is latched once by map_server -> transient local.
            map_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            # Costmaps are republished periodically (global 1 Hz, local 5 Hz in
            # pb_real_nav2.yaml).  A volatile reliable subscriber matches both
            # volatile and transient-local reliable Nav2 publishers and receives
            # every fresh update without latching a stale rolling window.
            costmap_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            plan_qos = QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            status_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._subs = [
                node.create_subscription(
                    OccupancyGrid,
                    args.map_topic,
                    lambda msg: self._grid_cb(msg, self.state.set_map),
                    map_qos,
                ),
                node.create_subscription(
                    OccupancyGrid,
                    args.global_costmap_topic,
                    lambda msg: self._grid_cb(msg, self.state.set_global_costmap),
                    costmap_qos,
                ),
                node.create_subscription(
                    OccupancyGrid,
                    args.local_costmap_topic,
                    lambda msg: self._grid_cb(msg, self.state.set_local_costmap),
                    costmap_qos,
                ),
                node.create_subscription(Path, args.plan_topic, self._plan_cb, plan_qos),
                node.create_subscription(
                    GoalStatusArray,
                    args.action_status_topic,
                    self._status_cb,
                    status_qos,
                ),
            ]
            node.create_timer(0.05, self._poll_pose)
        except Exception:
            self._cleanup_ros()
            raise

    # ---- Feed interface shared with DemoFeed ------------------------------
    def start(self) -> None:
        if self._started:
            return
        self._started = True
        self._thread = threading.Thread(target=self._spin, name="nav-dashboard-ros", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
        self._cleanup_ros()

    def _cleanup_ros(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            if self._node is not None:
                self._node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    def transform_for(self, frame_id: str):
        """Latest fixed<-frame rigid 2D transform, or None if unavailable."""
        frame = _norm_frame(frame_id)
        if not frame or frame == self._fixed_frame:
            return (0.0, 0.0, 0.0)
        try:
            tf = self._buffer.lookup_transform(
                self._fixed_frame, frame, rclpy.time.Time()
            )
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        return (float(t.x), float(t.y), _quat_yaw(q.x, q.y, q.z, q.w))

    # ---- message conversion ------------------------------------------------
    def _warn(self, key: str, text: str) -> None:
        now = time.monotonic()
        if now - self._warn_last.get(key, -1e9) >= 5.0:
            self._warn_last[key] = now
            if self._node is not None:
                self._node.get_logger().warning(text)

    def _grid_cb(self, msg: OccupancyGrid, setter) -> None:
        try:
            width = int(msg.info.width)
            height = int(msg.info.height)
            resolution = float(msg.info.resolution)
            if width <= 0 or height <= 0 or resolution <= 0.0:
                raise ValueError(f"invalid grid geometry {width}x{height} @ {resolution}")
            values = np.asarray(msg.data, dtype=np.int16)
            if values.size != width * height:
                raise ValueError(f"grid has {values.size} values, expected {width * height}")
            values = values.reshape((height, width)).copy()
            values.setflags(write=False)
            origin = msg.info.origin
            q = origin.orientation
            layer = GridLayer(
                width=width,
                height=height,
                resolution=resolution,
                origin_x=float(origin.position.x),
                origin_y=float(origin.position.y),
                origin_yaw=_quat_yaw(q.x, q.y, q.z, q.w),
                frame_id=_norm_frame(msg.header.frame_id) or self._fixed_frame,
                data=values,
                received_mono=time.monotonic(),
            )
            setter(layer)
        except Exception as exc:
            self._warn("grid", f"忽略无法解析的 OccupancyGrid: {exc}")

    def _plan_cb(self, msg: Path) -> None:
        try:
            now = time.monotonic()
            frame = _norm_frame(msg.header.frame_id) or self._fixed_frame
            raw = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            if frame != self._fixed_frame:
                tf = self.transform_for(frame)
                if tf is None:
                    self._warn("plan_tf", f"/plan 在 {frame} 系，等待 TF {self._fixed_frame}<-{frame}")
                    return
                tx, ty, yaw = tf
                c, s = math.cos(yaw), math.sin(yaw)
                points = [(tx + c * x - s * y, ty + s * x + c * y) for x, y in raw]
            else:
                points = raw
            self.state.set_plan(points, self._fixed_frame, now)
        except Exception as exc:
            self._warn("plan", f"忽略无法解析的路径: {exc}")

    def _status_cb(self, msg: GoalStatusArray) -> None:
        if not msg.status_list:
            return
        # GoalStatusArray does not promise an order.  Display the most recently
        # submitted goal; the index breaks ties when stamps are identical.
        def newest_key(item):
            index, status = item
            stamp = status.goal_info.stamp
            return (int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec), index)

        _index, latest = max(enumerate(msg.status_list), key=newest_key)
        self.state.set_action_status(latest.status, time.monotonic())

    def _poll_pose(self) -> None:
        try:
            tf = self._buffer.lookup_transform(
                self._fixed_frame, self._base_frame, rclpy.time.Time()
            )
        except Exception as exc:
            self._warn(
                "pose",
                f"等待 TF {self._fixed_frame}<-{self._base_frame}: {exc}",
            )
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        stamp = tf.header.stamp
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        self.state.set_pose(
            t.x,
            t.y,
            _quat_yaw(q.x, q.y, q.z, q.w),
            time.monotonic(),
            stamp_ns,
        )

    def _spin(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            rclpy.spin_once(self._node, timeout_sec=0.1)
