#!/usr/bin/env python3
"""ROS 2 feed for the live navigation dashboard.

By default this is the original read-only observer: subscriptions and TF only,
with no action client, publisher, enable request or navigation state change.
With the explicit ``--allow-goals`` opt-in it creates one
``NavigateThroughPoses`` action client for operator-selected waypoints.  It
still never creates a topic publisher or enables the chassis.
"""

from __future__ import annotations

import math
import threading
import time
from queue import Empty, SimpleQueue

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

from nav_dashboard_core import DashboardState, GridLayer, MissionBook, validate_route_poses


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
        self.writes_enabled = bool(getattr(args, "allow_goals", False))
        self._through_action = str(getattr(args, "through_action", "/navigate_through_poses"))
        self._mission = MissionBook()
        self._requests: SimpleQueue = SimpleQueue()
        self._through_client = None
        self._through_type = None
        self._through_goal_handle = None
        self._through_inflight_id = 0
        self._server_ready = False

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
            if self.writes_enabled:
                # Optional write path: lazy import so the default observer does
                # not even require nav2_msgs, and no action client is created.
                from nav2_msgs.action import NavigateThroughPoses
                from rclpy.action import ActionClient

                self._through_type = NavigateThroughPoses
                self._through_client = ActionClient(
                    node, NavigateThroughPoses, self._through_action
                )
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
        # Closing this process must not leave an operator-commanded mission
        # running unobserved.  Give the spin thread a brief chance to emit the
        # cancel request before the ROS node is destroyed.  Chassis enable is
        # intentionally untouched: cancelling Nav2 is not a hardware e-stop.
        if (
            self._through_client is not None
            and self._thread is not None
            and self._thread.is_alive()
            and self._mission.snapshot().busy
        ):
            self.cancel_route()
            deadline = time.monotonic() + 0.35
            while time.monotonic() < deadline and self._mission.snapshot().busy:
                time.sleep(0.02)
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

    # ---- optional operator waypoint write path -----------------------------
    def goals_available(self) -> bool:
        return bool(self.writes_enabled and self._server_ready)

    def mission_status(self):
        return self._mission.snapshot()

    def send_route(self, poses, frame_id: str):
        """Queue one NavigateThroughPoses goal; never enables the chassis."""
        if not self.writes_enabled:
            return False, "当前为只读模式；请用 --allow-goals 显式开启航点写入"
        ok, result = validate_route_poses(poses)
        if not ok:
            return False, result
        frame = str(frame_id or "").strip().lstrip("/")
        if not frame:
            return False, "缺少目标坐标系"
        if not self._server_ready or self._through_client is None:
            return (
                False,
                f"动作服务器 {self._through_action} 尚未就绪；确认 pb_real_nav 已启动并支持多航点导航",
            )
        snapshot = self.state.snapshot()
        status = snapshot.action_status
        status_age = (
            snapshot.now_mono - snapshot.action_status_mono
            if snapshot.action_status_mono is not None
            else None
        )
        if status in (1, 2, 3) and status_age is not None and status_age <= 15.0:
            return False, "检测到 NavigateToPose 单目标正在执行，请等待结束或先在 RViz 取消"
        pose = snapshot.pose
        if pose is None or snapshot.now_mono - pose.received_mono > 1.0:
            return False, "当前位姿 TF 未就绪或已过期，暂不发送航点"
        count = len(result)
        mission_id = self._mission.reserve(count, "正在提交航点给 Nav2…")
        if mission_id is None:
            return False, "已有航点任务正在执行，请等待结束或先取消"
        self._requests.put(("send", mission_id, result, frame))
        return True, f"已提交 {count} 个航点，等待 Nav2 受理（请确认底盘已使能）"

    def cancel_route(self):
        if not self.writes_enabled:
            return False, "当前为只读模式"
        status = self._mission.snapshot()
        if not status.busy:
            return False, "当前没有正在处理或执行的航点任务"
        self._mission.update(
            status.mission_id,
            "canceling",
            "已请求取消，等待 Nav2 响应…",
        )
        self._requests.put(("cancel", status.mission_id, None, ""))
        return True, "已向 Nav2 发送取消请求"

    def _start_mission(self, mission_id, poses, frame_id) -> None:
        if self._mission.snapshot().mission_id != mission_id:
            return
        if not self._server_ready or self._through_client is None:
            self._mission.update(
                mission_id,
                "error",
                f"动作服务器 {self._through_action} 不可用，航点未发送",
                remaining=0,
            )
            return
        try:
            from geometry_msgs.msg import PoseStamped

            goal = self._through_type.Goal()
            stamp = self._node.get_clock().now().to_msg()
            for waypoint in poses:
                pose = PoseStamped()
                pose.header.frame_id = frame_id
                pose.header.stamp = stamp
                pose.pose.position.x = float(waypoint.x)
                pose.pose.position.y = float(waypoint.y)
                pose.pose.position.z = 0.0
                pose.pose.orientation.x = 0.0
                pose.pose.orientation.y = 0.0
                pose.pose.orientation.z = math.sin(waypoint.yaw / 2.0)
                pose.pose.orientation.w = math.cos(waypoint.yaw / 2.0)
                goal.poses.append(pose)
            self._through_goal_handle = None
            self._through_inflight_id = mission_id
            future = self._through_client.send_goal_async(
                goal, feedback_callback=self._on_feedback
            )
            future.add_done_callback(
                lambda done, mid=mission_id: self._on_goal_response(done, mid)
            )
        except Exception as exc:
            self._through_inflight_id = 0
            self._mission.update(
                mission_id, "error", f"发送航点失败: {exc}", remaining=0
            )
            if self._node is not None:
                self._node.get_logger().error(f"发送 NavigateThroughPoses 失败: {exc}")

    def _request_cancel(self, mission_id) -> None:
        if mission_id != self._through_inflight_id:
            return
        handle = self._through_goal_handle
        if handle is None:
            # Goal response has not arrived yet.  It will immediately cancel
            # once Nav2 accepts the pending goal (phase is already canceling).
            return
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(self._on_cancel_response)
        except Exception as exc:
            self._mission.update(
                mission_id,
                "error",
                f"取消请求发送失败: {exc}；请用 RViz / 遥控急停处理",
            )
            if self._node is not None:
                self._node.get_logger().error(f"取消 NavigateThroughPoses 失败: {exc}")

    def _on_cancel_response(self, future) -> None:
        try:
            future.result()
        except Exception as exc:
            if self._node is not None:
                self._node.get_logger().warning(f"Nav2 取消响应失败: {exc}")

    def _on_goal_response(self, future, mission_id) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            if self._through_inflight_id == mission_id:
                self._through_inflight_id = 0
            self._mission.update(
                mission_id, "error", f"Nav2 未响应航点请求: {exc}", remaining=0
            )
            if self._node is not None:
                self._node.get_logger().error(f"NavigateThroughPoses 请求失败: {exc}")
            return
        if not goal_handle.accepted:
            if self._through_inflight_id == mission_id:
                self._through_inflight_id = 0
                self._through_goal_handle = None
            self._mission.update(
                mission_id, "rejected", "Nav2 拒绝了航点目标（检查坐标系、位姿和地图）", remaining=0
            )
            return
        self._through_goal_handle = goal_handle
        status = self._mission.snapshot()
        if status.mission_id == mission_id:
            if status.phase == "canceling":
                message = "Nav2 已受理，正在取消…"
            else:
                message = (
                    f"Nav2 已受理 {status.waypoint_count} 个航点，等待开始执行"
                )
            self._mission.update(mission_id, status.phase, message)
        try:
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda done, mid=mission_id: self._on_result_response(done, mid)
            )
            if status.mission_id == mission_id and status.phase == "canceling":
                cancel_future = goal_handle.cancel_goal_async()
                cancel_future.add_done_callback(self._on_cancel_response)
        except Exception as exc:
            self._mission.update(
                mission_id, "error", f"等待 Nav2 结果失败: {exc}", remaining=0
            )

    def _on_feedback(self, feedback_message) -> None:
        mission_id = self._through_inflight_id
        status = self._mission.snapshot()
        if mission_id == 0 or status.mission_id != mission_id or not status.busy:
            return
        try:
            feedback = feedback_message.feedback
            remaining = getattr(feedback, "number_of_poses_remaining", None)
            distance = getattr(feedback, "distance_remaining", None)
            if status.phase == "canceling":
                phase = "canceling"
                message = "正在取消航点任务，等待 Nav2 停止…"
            else:
                phase = "active"
                if distance is not None and math.isfinite(float(distance)):
                    message = f"Nav2 执行中 · 剩余路程 {float(distance):.2f} m"
                else:
                    message = "Nav2 执行中…"
            self._mission.update(
                mission_id,
                phase,
                message,
                remaining=remaining if remaining is not None else None,
                distance_remaining=(
                    float(distance)
                    if distance is not None and math.isfinite(float(distance))
                    else None
                ),
            )
        except Exception:
            pass

    def _on_result_response(self, future, mission_id) -> None:
        try:
            wrapped = future.result()
            result_status = int(wrapped.status)
            error = str(getattr(wrapped.result, "error_msg", "") or "")
        except Exception as exc:
            result_status = -1
            error = str(exc)
        if self._through_inflight_id == mission_id:
            self._through_inflight_id = 0
            self._through_goal_handle = None
        status = self._mission.snapshot()
        if status.mission_id != mission_id:
            return
        if result_status == GoalStatus.STATUS_SUCCEEDED:
            self._mission.update(
                mission_id,
                "succeeded",
                f"Nav2 已完成 {status.waypoint_count} 个航点",
                remaining=0,
                distance_remaining=0.0,
            )
        elif result_status == GoalStatus.STATUS_CANCELED:
            self._mission.update(
                mission_id, "canceled", "Nav2 已取消航点任务", remaining=0
            )
        elif result_status == GoalStatus.STATUS_ABORTED:
            detail = f"：{error}" if error else ""
            self._mission.update(
                mission_id, "aborted", f"Nav2 中止航点任务{detail}", remaining=0
            )
        else:
            self._mission.update(
                mission_id,
                "error",
                f"Nav2 返回未知结果 status={result_status}{(' ' + error) if error else ''}",
                remaining=0,
            )

    def _drain_requests(self) -> None:
        while True:
            try:
                kind, mission_id, poses, frame_id = self._requests.get_nowait()
            except Empty:
                return
            if kind == "send":
                self._start_mission(mission_id, poses, frame_id)
            elif kind == "cancel":
                self._request_cancel(mission_id)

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
            if self._through_client is not None:
                try:
                    self._server_ready = bool(self._through_client.server_is_ready())
                    self._drain_requests()
                except Exception as exc:
                    if self._node is not None:
                        self._node.get_logger().error(f"航点动作处理异常: {exc}")
            rclpy.spin_once(self._node, timeout_sec=0.1)
