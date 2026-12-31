#!/usr/bin/env python3
"""ROS 2 feed for the live navigation dashboard.

By default this is the original read-only observer: subscriptions and TF only,
with no action client, publisher, enable request or navigation state change.
With the explicit ``--allow-goals`` opt-in it creates one ``NavigateToPose``
action client and executes operator-selected waypoints one at a time.  It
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
        self._goal_action = str(getattr(args, "goal_action", "/navigate_to_pose"))
        self._mission = MissionBook()
        self._requests: SimpleQueue = SimpleQueue()
        self._goal_client = None
        self._goal_type = None
        self._goal_handle = None
        self._active_mission = 0
        self._active_index = 0
        self._mission_poses = ()
        self._mission_frame = ""
        self._token = 0
        self._cancel_requested_token = 0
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
                from nav2_msgs.action import NavigateToPose
                from rclpy.action import ActionClient

                self._goal_type = NavigateToPose
                self._goal_client = ActionClient(
                    node, NavigateToPose, self._goal_action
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
            self._goal_client is not None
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
        """Queue one waypoint mission; each point becomes a NavigateToPose goal."""
        if not self.writes_enabled:
            return False, "当前为只读模式；请用 --allow-goals 显式开启航点写入"
        ok, result = validate_route_poses(poses)
        if not ok:
            return False, result
        frame = str(frame_id or "").strip().lstrip("/")
        if not frame:
            return False, "缺少目标坐标系"
        if not self._server_ready or self._goal_client is None:
            return (
                False,
                f"动作服务器 {self._goal_action} 尚未就绪；确认 pb_real_nav 已启动并支持单点导航",
            )
        snapshot = self.state.snapshot()
        status = snapshot.action_status
        status_age = (
            snapshot.now_mono - snapshot.action_status_mono
            if snapshot.action_status_mono is not None
            else None
        )
        if status in (1, 2, 3) and status_age is not None and status_age <= 15.0:
            return False, "检测到外部 NavigateToPose 目标正在执行，请等待结束或先在 RViz 取消"
        pose = snapshot.pose
        if pose is None or snapshot.now_mono - pose.received_mono > 1.0:
            return False, "当前位姿 TF 未就绪或已过期，暂不发送航点"
        count = len(result)
        mission_id = self._mission.reserve(count, f"正在提交 {count} 个航点（逐点执行）…")
        if mission_id is None:
            return False, "已有航点任务正在执行，请等待结束或先取消"
        self._requests.put(("send", mission_id, result, frame))
        return True, f"已提交 {count} 个航点，将逐点发给 Nav2（请确认底盘已使能）"

    def cancel_route(self):
        if not self.writes_enabled:
            return False, "当前为只读模式"
        status = self._mission.snapshot()
        if not status.busy:
            return False, "当前没有正在处理或执行的航点任务"
        if status.waypoint_index:
            message = (
                f"已请求取消第 {status.waypoint_index}/{status.waypoint_count} 个航点，"
                "等待 Nav2 响应…"
            )
        else:
            message = "已请求取消，航点尚未发送…"
        self._mission.update(status.mission_id, "canceling", message)
        self._requests.put(("cancel", status.mission_id, None, ""))
        return True, "已向 Nav2 发送取消请求"

    def _log(self, level: str, text: str) -> None:
        if self._node is None:
            return
        try:
            getattr(self._node.get_logger(), level)(text)
        except Exception:
            pass

    def _start_mission(self, mission_id, poses, frame_id) -> None:
        status = self._mission.snapshot()
        if status.mission_id != mission_id or not status.busy:
            return
        if status.phase == "canceling":
            self._mission.update(
                mission_id,
                "canceled",
                "已取消航点任务，未向 Nav2 发送任何航点",
                remaining=0,
            )
            return
        self._mission_poses = tuple(poses)
        self._mission_frame = str(frame_id)
        self._active_mission = 0
        self._goal_handle = None
        self._start_waypoint(mission_id, 0)

    def _start_waypoint(self, mission_id, index: int) -> None:
        status = self._mission.snapshot()
        if status.mission_id != mission_id or not status.busy:
            return
        if status.phase == "canceling":
            self._mission.update(
                mission_id,
                "canceled",
                "已取消航点任务，后续航点未发送",
                remaining=0,
                distance_remaining=None,
            )
            return
        total = len(self._mission_poses)
        if index < 0 or index >= total or total != status.waypoint_count:
            self._mission.update(
                mission_id,
                "error",
                "航点序列状态不一致，任务已停止",
                remaining=0,
                distance_remaining=None,
            )
            return
        if not self._server_ready or self._goal_client is None:
            self._mission.update(
                mission_id,
                "error",
                f"动作服务器 {self._goal_action} 不可用，航点未发送",
                remaining=0,
                distance_remaining=None,
            )
            return
        waypoint = self._mission_poses[index]
        try:
            from geometry_msgs.msg import PoseStamped

            goal = self._goal_type.Goal()
            pose = PoseStamped()
            pose.header.frame_id = self._mission_frame
            pose.header.stamp = self._node.get_clock().now().to_msg()
            pose.pose.position.x = float(waypoint.x)
            pose.pose.position.y = float(waypoint.y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = math.sin(waypoint.yaw / 2.0)
            pose.pose.orientation.w = math.cos(waypoint.yaw / 2.0)
            goal.pose = pose
        except Exception as exc:
            self._mission.update(
                mission_id, "error", f"构造航点目标失败: {exc}", remaining=0
            )
            self._log("error", f"构造 NavigateToPose 目标失败: {exc}")
            return

        # A token identifies exactly one in-flight single-point goal.  Any late
        # feedback/result from an earlier goal cannot advance this mission.
        self._token += 1
        token = self._token
        self._cancel_requested_token = 0
        self._active_mission = mission_id
        self._active_index = index
        self._goal_handle = None
        number = index + 1
        self._mission.update(
            mission_id,
            "sending",
            f"正在发送第 {number}/{total} 个航点…",
            remaining=total - index,
            distance_remaining=None,
            waypoint_index=number,
        )
        try:
            future = self._goal_client.send_goal_async(
                goal,
                feedback_callback=lambda feedback, mid=mission_id, idx=index, tok=token: (
                    self._on_feedback(feedback, mid, idx, tok)
                ),
            )
            future.add_done_callback(
                lambda done, mid=mission_id, idx=index, tok=token: (
                    self._on_goal_response(done, mid, idx, tok)
                )
            )
        except Exception as exc:
            self._active_mission = 0
            self._goal_handle = None
            self._token += 1
            self._mission.update(
                mission_id, "error", f"发送第 {number}/{total} 个航点失败: {exc}", remaining=0
            )
            self._log("error", f"发送 NavigateToPose 失败: {exc}")

    def _is_current(self, mission_id, index, token) -> bool:
        status = self._mission.snapshot()
        return bool(
            token == self._token
            and self._active_mission == mission_id
            and self._active_index == index
            and status.mission_id == mission_id
            and status.busy
        )

    def _send_cancel(self, handle, mission_id, token) -> None:
        if token != self._token or self._cancel_requested_token == token:
            return
        self._cancel_requested_token = token
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(
                lambda done, mid=mission_id, tok=token: (
                    self._on_cancel_response(done, mid, tok)
                )
            )
        except Exception as exc:
            if self._is_current(mission_id, self._active_index, token):
                status = self._mission.snapshot()
                self._mission.update(
                    mission_id,
                    "canceling",
                    f"取消请求发送失败: {exc}；请用遥控急停处理",
                )
                self._log(
                    "error",
                    f"取消第 {status.waypoint_index}/{status.waypoint_count} 个 NavigateToPose 失败: {exc}",
                )

    def _request_cancel(self, mission_id) -> None:
        status = self._mission.snapshot()
        if status.mission_id != mission_id or status.phase != "canceling":
            return
        if self._active_mission != mission_id:
            # Cancellation arrived before the first goal, or between two goals.
            self._mission.update(
                mission_id,
                "canceled",
                "已取消航点任务，后续航点未发送",
                remaining=0,
                distance_remaining=None,
            )
            return
        handle = self._goal_handle
        if handle is None:
            # Goal response has not arrived yet.  _on_goal_response will send
            # the cancel immediately once Nav2 accepts the pending goal.
            return
        self._send_cancel(handle, mission_id, self._token)

    def _on_cancel_response(self, future, mission_id=None, token=None) -> None:
        try:
            future.result()
        except Exception as exc:
            if token == self._token and self._active_mission == mission_id:
                self._log("warning", f"Nav2 取消响应失败: {exc}")

    def _on_goal_response(self, future, mission_id, index, token) -> None:
        if not self._is_current(mission_id, index, token):
            return
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._active_mission = 0
            self._goal_handle = None
            self._token += 1
            self._mission.update(
                mission_id,
                "error",
                f"Nav2 未响应第 {index + 1} 个航点请求: {exc}",
                remaining=0,
            )
            self._log("error", f"NavigateToPose 请求失败: {exc}")
            return
        if not goal_handle.accepted:
            self._active_mission = 0
            self._goal_handle = None
            self._token += 1
            self._mission.update(
                mission_id,
                "rejected",
                f"Nav2 拒绝了第 {index + 1} 个航点（检查坐标系、位姿和地图）",
                remaining=0,
            )
            return
        self._goal_handle = goal_handle
        status = self._mission.snapshot()
        total = status.waypoint_count
        number = index + 1
        if status.phase == "canceling":
            phase = "canceling"
            message = f"第 {number}/{total} 个航点已受理，正在取消…"
        else:
            phase = "active"
            message = f"第 {number}/{total} 个航点已受理，开始执行"
        self._mission.update(
            mission_id,
            phase,
            message,
            remaining=total - index,
            distance_remaining=None,
            waypoint_index=number,
        )
        try:
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda done, mid=mission_id, idx=index, tok=token: (
                    self._on_result_response(done, mid, idx, tok)
                )
            )
        except Exception as exc:
            self._active_mission = 0
            self._goal_handle = None
            self._token += 1
            self._mission.update(
                mission_id,
                "error",
                f"等待第 {number}/{total} 个航点结果失败: {exc}",
                remaining=0,
            )
            return
        if self._mission.snapshot().phase == "canceling":
            self._send_cancel(goal_handle, mission_id, token)

    def _on_feedback(self, feedback_message, mission_id, index, token) -> None:
        if not self._is_current(mission_id, index, token):
            return
        try:
            status = self._mission.snapshot()
            feedback = feedback_message.feedback
            distance = getattr(feedback, "distance_remaining", None)
            distance_value = None
            if distance is not None and math.isfinite(float(distance)):
                distance_value = float(distance)
            recoveries = getattr(feedback, "number_of_recoveries", 0)
            total = status.waypoint_count
            number = index + 1
            if status.phase == "canceling":
                phase = "canceling"
                message = f"正在取消第 {number}/{total} 个航点，等待 Nav2 停止…"
            else:
                phase = "active"
                if distance_value is not None:
                    message = f"第 {number}/{total} 个航点 · 剩余路程 {distance_value:.2f} m"
                else:
                    message = f"第 {number}/{total} 个航点执行中…"
                if recoveries:
                    message = f"{message} · Nav2 恢复 {int(recoveries)} 次"
            self._mission.update(
                mission_id,
                phase,
                message,
                remaining=total - index,
                distance_remaining=distance_value,
                waypoint_index=number,
            )
        except Exception:
            pass

    def _on_result_response(self, future, mission_id, index, token) -> None:
        if not self._is_current(mission_id, index, token):
            return
        try:
            wrapped = future.result()
            result_status = int(wrapped.status)
            error = str(getattr(wrapped.result, "error_msg", "") or "")
        except Exception as exc:
            result_status = -1
            error = str(exc)
        if token != self._token:
            return
        status = self._mission.snapshot()
        if status.mission_id != mission_id:
            return
        # The active goal is over (or its result is unavailable).  Invalidate
        # its callbacks before deciding whether another goal may be sent.
        self._active_mission = 0
        self._goal_handle = None
        self._token += 1
        total = status.waypoint_count
        number = index + 1
        if status.phase == "canceling":
            self._mission.update(
                mission_id,
                "canceled",
                f"已取消航点任务（停在第 {number}/{total} 个航点）",
                remaining=0,
                distance_remaining=None,
                waypoint_index=number,
            )
        elif result_status == GoalStatus.STATUS_SUCCEEDED:
            if index + 1 < total:
                self._mission.update(
                    mission_id,
                    "active",
                    f"第 {number}/{total} 个航点已完成，准备下一个航点",
                    remaining=total - index - 1,
                    distance_remaining=None,
                    waypoint_index=number,
                )
                # Only an explicit success advances the sequence.  The next
                # goal is emitted by the executor loop, never by a retry timer.
                self._requests.put(("next", mission_id, index + 1, ""))
            else:
                self._mission.update(
                    mission_id,
                    "succeeded",
                    f"已完成全部 {total} 个航点",
                    remaining=0,
                    distance_remaining=0.0,
                    waypoint_index=total,
                )
        elif result_status == GoalStatus.STATUS_CANCELED:
            self._mission.update(
                mission_id,
                "canceled",
                f"第 {number}/{total} 个航点已取消，任务已停止",
                remaining=0,
                distance_remaining=None,
                waypoint_index=number,
            )
        elif result_status == GoalStatus.STATUS_ABORTED:
            detail = f"：{error}" if error else ""
            self._mission.update(
                mission_id,
                "aborted",
                f"第 {number}/{total} 个航点失败，任务已停止（不自动重试）{detail}",
                remaining=0,
                distance_remaining=None,
                waypoint_index=number,
            )
            self._log("error", f"第 {number}/{total} 个航点被 Nav2 中止{detail}")
        else:
            self._mission.update(
                mission_id,
                "error",
                f"第 {number}/{total} 个航点返回未知结果 status={result_status}"
                f"{(' ' + error) if error else ''}；任务已停止",
                remaining=0,
                distance_remaining=None,
                waypoint_index=number,
            )

    def _drain_requests(self) -> None:
        while True:
            try:
                kind, mission_id, payload, frame_id = self._requests.get_nowait()
            except Empty:
                return
            if kind == "send":
                self._start_mission(mission_id, payload, frame_id)
            elif kind == "next":
                self._start_waypoint(mission_id, int(payload))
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
            if self._goal_client is not None:
                try:
                    self._server_ready = bool(self._goal_client.server_is_ready())
                    self._drain_requests()
                except Exception as exc:
                    if self._node is not None:
                        self._node.get_logger().error(f"航点动作处理异常: {exc}")
            rclpy.spin_once(self._node, timeout_sec=0.1)
