"""Closed-loop yaw scan bridge driven by the upcoming navigation path.

Safety properties:
* disabled by default; enabling still requires fresh SP feedback, fresh yaw
  joint feedback, a valid gimbal flag, and a fresh planned path;
* only SP mode 1 (control) or mode 0 (release) are emitted, never fire mode;
* commands use a bounded relative offset and a ramped setpoint;
* any loss of freshness/validity while controlling releases SP immediately.

This node owns the SP PTY while active, so do not run another SP writer
(for example auto_aim_test) against the same proxy concurrently.
"""
import json
import math
import os
import select
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
import tty

from .geometry import quaternion_matrix
from .gimbal_sp import (SP_COMMAND_MODE_CONTROL, SpStatusParser,
                        pack_command, pack_release, target_world_yaw)
from .scan_safety import (CorridorReport, PolarObservation, VisibilityConfig,
                          evaluate_corridor, route_corridor)
from .scan_scheduler import (Pose2D, RouteBlindSpotScheduler, approach_offset,
                             wrap_angle)


def _yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _rotate_xy(q, x, y):
    """Rotate a 2D point by a unit quaternion's yaw component."""
    yaw = _yaw_from_quaternion(q)
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


class GimbalScanner(Node):
    def __init__(self):
        super().__init__("gimbal_scanner")
        self.declare_parameter("enabled", False)
        self.declare_parameter("proxy_topic", "/sp_proxy")
        self.declare_parameter("local_plan_topic", "/local_plan")
        self.declare_parameter("global_plan_topic", "/plan")
        self.declare_parameter("joint_state_topic", "/gimbal_joint_state")
        self.declare_parameter("valid_topic", "/gimbal_state_valid")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("joint_name", "gimbal_yaw_joint")
        self.declare_parameter("command_hz", 20.0)
        self.declare_parameter("status_timeout_s", 0.20)
        self.declare_parameter("joint_timeout_s", 0.40)
        self.declare_parameter("plan_timeout_s", 2.0)
        self.declare_parameter("right_scan_offset_deg", -75.0)
        self.declare_parameter("max_scan_rate_deg_s", 75.0)
        self.declare_parameter("lookahead_min_m", 0.35)
        self.declare_parameter("lookahead_max_m", 2.0)
        self.declare_parameter("enter_right_deg", 15.0)
        self.declare_parameter("exit_right_deg", 6.0)
        self.declare_parameter("min_hold_s", 0.8)
        self.declare_parameter("release_hold_s", 0.4)
        self.declare_parameter("max_path_deviation_m", 1.5)
        self.declare_parameter("release_frames", 10)
        # Forward visibility gate.  The chassis command subscriber is remapped
        # onto gated_cmd_topic by pb_real_nav.launch.py.
        self.declare_parameter("controller_cmd_topic", "/cmd_vel")
        self.declare_parameter("gated_cmd_topic", "/chassis_cmd_vel")
        self.declare_parameter("cloud_topic", "/livox/lidar/pointcloud")
        self.declare_parameter("guard_lookahead_min_m", 0.35)
        self.declare_parameter("guard_lookahead_max_m", 2.60)
        self.declare_parameter("guard_sample_step_m", 0.08)
        self.declare_parameter("corridor_half_width_m", 0.42)
        self.declare_parameter("corridor_lateral_step_m", 0.14)
        self.declare_parameter("min_obstacle_z_m", 0.08)
        self.declare_parameter("max_obstacle_z_m", 1.50)
        # Keep near returns: the guarded corridor starts at 0.35 m and the
        # footprint reaches 0.30 m ahead, so discarding returns below 0.45 m
        # would let a close obstacle look like free space.
        self.declare_parameter("sensor_min_range_m", 0.15)
        self.declare_parameter("coverage_range_m", 12.0)
        self.declare_parameter("visibility_bin_deg", 0.75)
        self.declare_parameter("visibility_padding_bins", 1)
        self.declare_parameter("obstacle_clearance_m", 0.12)
        self.declare_parameter("cloud_timeout_s", 0.35)
        self.declare_parameter("controller_cmd_timeout_s", 0.15)
        self.declare_parameter("visibility_trigger_right_deg", 6.0)
        self.declare_parameter("scan_angle_tolerance_deg", 4.0)
        self.declare_parameter("scan_stop_stable_s", 0.25)
        self.declare_parameter("scan_settle_s", 0.50)
        self.declare_parameter("scan_min_frames", 6)
        self.declare_parameter("scan_max_wait_s", 3.0)

        self.proxy_path = None
        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.joint_name = self.get_parameter("joint_name").value
        self.command_hz = float(self.get_parameter("command_hz").value)
        self.status_timeout = float(self.get_parameter("status_timeout_s").value)
        self.joint_timeout = float(self.get_parameter("joint_timeout_s").value)
        self.plan_timeout = float(self.get_parameter("plan_timeout_s").value)
        self.max_scan_rate = math.radians(
            float(self.get_parameter("max_scan_rate_deg_s").value))
        self.release_frames = int(self.get_parameter("release_frames").value)
        if not (1.0 <= self.command_hz <= 100.0):
            raise ValueError("command_hz out of range")
        if min(self.status_timeout, self.joint_timeout, self.plan_timeout) <= 0:
            raise ValueError("timeouts must be positive")
        if self.max_scan_rate <= 0 or not (1 <= self.release_frames <= 50):
            raise ValueError("invalid rate/release configuration")
        max_scheduler_deviation = float(
            self.get_parameter("max_path_deviation_m").value)

        self.scheduler = RouteBlindSpotScheduler(
            lookahead_min_m=float(self.get_parameter("lookahead_min_m").value),
            lookahead_max_m=float(self.get_parameter("lookahead_max_m").value),
            enter_right_deg=float(self.get_parameter("enter_right_deg").value),
            exit_right_deg=float(self.get_parameter("exit_right_deg").value),
            right_scan_offset_deg=float(
                self.get_parameter("right_scan_offset_deg").value),
            min_hold_s=float(self.get_parameter("min_hold_s").value),
            release_hold_s=float(self.get_parameter("release_hold_s").value),
            max_path_deviation_m=max_scheduler_deviation)
        self.visibility = VisibilityConfig(
            corridor_half_width=float(self.get_parameter("corridor_half_width_m").value),
            corridor_lateral_step=float(
                self.get_parameter("corridor_lateral_step_m").value),
            lookahead_min=float(self.get_parameter("guard_lookahead_min_m").value),
            lookahead_max=float(self.get_parameter("guard_lookahead_max_m").value),
            sample_step=float(self.get_parameter("guard_sample_step_m").value),
            max_path_deviation=max_scheduler_deviation,
            min_obstacle_z=float(self.get_parameter("min_obstacle_z_m").value),
            max_obstacle_z=float(self.get_parameter("max_obstacle_z_m").value),
            sensor_min_range=float(self.get_parameter("sensor_min_range_m").value),
            coverage_range=float(self.get_parameter("coverage_range_m").value),
            visibility_bin_rad=math.radians(
                float(self.get_parameter("visibility_bin_deg").value)),
            visibility_padding_bins=int(
                self.get_parameter("visibility_padding_bins").value),
            obstacle_clearance=float(
                self.get_parameter("obstacle_clearance_m").value))
        self.cloud_timeout = float(self.get_parameter("cloud_timeout_s").value)
        self.controller_cmd_timeout = float(
            self.get_parameter("controller_cmd_timeout_s").value)
        self.visibility_trigger_right = math.radians(float(
            self.get_parameter("visibility_trigger_right_deg").value))
        self.scan_angle_tolerance = math.radians(float(
            self.get_parameter("scan_angle_tolerance_deg").value))
        self.scan_stop_stable = float(self.get_parameter("scan_stop_stable_s").value)
        self.scan_settle = float(self.get_parameter("scan_settle_s").value)
        self.scan_min_frames = int(self.get_parameter("scan_min_frames").value)
        self.scan_max_wait = float(self.get_parameter("scan_max_wait_s").value)
        if min(self.cloud_timeout, self.controller_cmd_timeout, self.scan_angle_tolerance,
               self.scan_stop_stable, self.scan_settle, self.scan_max_wait) <= 0:
            raise ValueError("visibility timing parameters must be positive")
        if self.scan_min_frames < 1 or self.visibility_trigger_right < 0:
            raise ValueError("invalid visibility thresholds")

        self.fd = None
        self.parser = SpStatusParser()
        self.sp_status = None
        self.status_rx = 0.0
        self.joint_yaw = None
        self.joint_rx = 0.0
        self.state_valid = False
        self.valid_rx = 0.0
        self.local_plan = None
        self.local_rx = 0.0
        self.global_plan = None
        self.global_rx = 0.0
        self.plan_name = "none"
        self.active_output = False
        self.release_left = 0
        self.offset_cmd = None
        self.last_tick = None
        self.last_log = 0.0
        self.last_state = None
        self.last_guard_state = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.controller_cmd = None
        self.controller_cmd_rx = 0.0
        self.gated_forwarded = False
        self.cloud_observation = None
        self.cloud_rx = 0.0
        self.cloud_frames = 0
        self.cloud_errors = 0
        self.accumulator = None
        self.accum_frames = 0
        self.accumulating = False
        self.settle_started_at = None
        self.visibility_right_latched = False
        self.visibility_clear_since = None
        self.scan_verified = False
        self.scan_started_at = None
        self.angle_ok_since = None
        self.stationary_since = None
        self.guard_last_pose = None
        self.corridor_samples = np.empty((0, 2))
        self.corridor_report = None
        self.guard_open = False
        self.guard_state = "init"
        self.guard_reason = "initializing"
        self.wanted_offset = None

        qos_proxy = QoSProfile(depth=10,
                               reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, self.get_parameter("proxy_topic").value,
                                 self._on_proxy, qos_proxy)
        self.create_subscription(Path, self.get_parameter("local_plan_topic").value,
                                 lambda m: self._on_plan(m, True), 10)
        self.create_subscription(Path, self.get_parameter("global_plan_topic").value,
                                 lambda m: self._on_plan(m, False), 10)
        self.create_subscription(JointState,
                                 self.get_parameter("joint_state_topic").value,
                                 self._on_joint_state, 10)
        self.create_subscription(Bool, self.get_parameter("valid_topic").value,
                                 self._on_valid, 10)
        self.create_subscription(Twist, self.get_parameter("controller_cmd_topic").value,
                                 self._on_controller_cmd, 10)
        self.create_subscription(PointCloud2, self.get_parameter("cloud_topic").value,
                                 self._on_cloud, qos_profile_sensor_data)
        self.gated_cmd_pub = self.create_publisher(
            Twist, self.get_parameter("gated_cmd_topic").value, 10)
        self.status_pub = self.create_publisher(String, "gimbal_scan_status", 10)
        self.timer = self.create_timer(1.0 / self.command_hz, self._tick)
        self.get_logger().info(
            "gimbal scanner ready; control is disabled unless enabled:=true")

    def _on_proxy(self, msg):
        # The topic name is /sp_proxy, but its payload is the actual PTY path
        # allocated by chassis_node (for example /dev/pts/2).
        path = msg.data.strip()
        if not path.startswith("/dev/"):
            self.get_logger().warning("ignoring invalid SP proxy path: %r" % path)
            return
        if self.fd is not None and path == self.proxy_path:
            return
        self.proxy_path = path
        self._open_proxy()

    def _open_proxy(self):
        if not self.proxy_path:
            return
        self._close_proxy()
        try:
            fd = os.open(self.proxy_path,
                         os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            tty.setraw(fd)
        except OSError as exc:
            self.get_logger().warning("cannot open SP proxy %s: %s" %
                                      (self.proxy_path, exc))
            return
        self.fd = fd
        self.parser.reset()
        self.sp_status = None
        self.status_rx = 0.0
        # Discard bytes accumulated while no reader was attached.
        try:
            while True:
                if not os.read(fd, 4096):
                    break
        except (BlockingIOError, OSError):
            pass
        self.get_logger().info("attached to SP proxy %s" % self.proxy_path)

    def _close_proxy(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
        self.fd = None
        self.sp_status = None
        self.status_rx = 0.0

    def _on_plan(self, msg, local):
        now = time.monotonic()
        if len(msg.poses) < 2 or len(msg.poses) > 10000:
            points = []
        else:
            points = [(p.pose.position.x, p.pose.position.y)
                      for p in msg.poses]
            if not all(math.isfinite(v) for p in points for v in p):
                points = []
        frame = msg.header.frame_id.strip()
        if local:
            self.local_plan, self.local_rx = (frame, points), now
        else:
            self.global_plan, self.global_rx = (frame, points), now

    def _on_joint_state(self, msg):
        if self.joint_name not in msg.name:
            return
        index = msg.name.index(self.joint_name)
        if index < len(msg.position) and math.isfinite(msg.position[index]):
            self.joint_yaw = wrap_angle(msg.position[index])
            self.joint_rx = time.monotonic()

    def _on_valid(self, msg):
        self.state_valid = bool(msg.data)
        self.valid_rx = time.monotonic()

    def _on_controller_cmd(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        if not all(math.isfinite(value) for value in values):
            self.controller_cmd = None
            return
        command = Twist()
        command.linear.x, command.linear.y, command.linear.z = msg.linear.x, msg.linear.y, msg.linear.z
        command.angular.x, command.angular.y, command.angular.z = msg.angular.x, msg.angular.y, msg.angular.z
        self.controller_cmd = command
        self.controller_cmd_rx = time.monotonic()

    def _on_cloud(self, msg):
        if not bool(self.get_parameter("enabled").value):
            return
        if not msg.header.frame_id.strip():
            return
        try:
            # Livox PointCloud2 has mixed field dtypes (float32 xyz plus
            # uint16 tag/line etc.), which read_points_numpy rejects.  The
            # generator supports heterogeneous fields and this cloud is only
            # about ten thousand points per frame.
            raw_points = list(point_cloud2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True))
            # Humble yields numpy.void records; convert each record to a
            # plain tuple so numpy does not keep the named structured dtype.
            points = np.array(
                [tuple(point) for point in raw_points],
                dtype=np.float64).reshape(-1, 3)
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, msg.header.frame_id, Time())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            rotation_matrix = quaternion_matrix((rotation.x, rotation.y, rotation.z, rotation.w))
            base_points = points @ rotation_matrix.T + np.array(
                [translation.x, translation.y, translation.z], dtype=float)
            observation = PolarObservation.from_points_base(
                base_points, self.visibility)
        except Exception as exc:
            self.cloud_errors += 1
            if self.cloud_errors == 1 or self.cloud_errors % 100 == 0:
                self.get_logger().warning(
                    "cannot convert lidar cloud to base frame (%d errors): %s" %
                    (self.cloud_errors, exc))
            return
        now = time.monotonic()
        self.cloud_observation = observation
        self.cloud_rx = now
        self.cloud_frames += 1
        if self.accumulating:
            if self.accumulator is None:
                self.accumulator = observation
                self.accum_frames = 1
            else:
                self.accumulator = self.accumulator.merged(observation)
                self.accum_frames += 1

    def _reset_accumulation(self):
        self.accumulating = False
        self.accumulator = None
        self.accum_frames = 0
        self.settle_started_at = None

    def _reset_scan_progress(self):
        self.scan_verified = False
        self.scan_started_at = None
        self.angle_ok_since = None
        self.stationary_since = None
        self.guard_last_pose = None
        self._reset_accumulation()

    def _reset_visibility_state(self):
        self.visibility_right_latched = False
        self.visibility_clear_since = None
        self._reset_scan_progress()

    def _update_visibility_latch(self, now, decision, report, cloud_fresh):
        if not cloud_fresh or report is None:
            self.visibility_clear_since = None
            return
        if not self.visibility_right_latched:
            if (report.status == "unobserved"
                    and decision.demand_deg >= self.visibility_trigger_right):
                self.visibility_right_latched = True
                self.visibility_clear_since = None
            return
        exit_right = float(self.get_parameter("exit_right_deg").value)
        release_hold = float(self.get_parameter("release_hold_s").value)
        if decision.demand_deg <= exit_right and report.status == "clear":
            if self.visibility_clear_since is None:
                self.visibility_clear_since = now
            if now - self.visibility_clear_since >= release_hold:
                self.visibility_right_latched = False
                self.visibility_clear_since = None
        else:
            self.visibility_clear_since = None

    def _publish_guard_cmd(self, now, allow):
        output = Twist()
        forward = (allow and self.controller_cmd is not None
                   and now - self.controller_cmd_rx <= self.controller_cmd_timeout)
        if forward:
            source = self.controller_cmd
            output.linear.x, output.linear.y, output.linear.z = (
                source.linear.x, source.linear.y, source.linear.z)
            output.angular.x, output.angular.y, output.angular.z = (
                source.angular.x, source.angular.y, source.angular.z)
        self.gated_cmd_pub.publish(output)
        self.gated_forwarded = bool(forward)

    def _read_status(self, now):
        if self.fd is None:
            return
        try:
            while True:
                data = os.read(self.fd, 4096)
                if not data:
                    break
                statuses = self.parser.feed(data)
                if statuses:
                    self.sp_status = statuses[-1]
                    self.status_rx = now
        except BlockingIOError:
            return
        except OSError as exc:
            self.get_logger().warning("SP proxy read failed: %s" % exc)
            self._close_proxy()

    def _write(self, payload):
        if self.fd is None:
            return False
        try:
            ready = select.select([], [self.fd], [], 0.02)[1]
            if not ready:
                return False
            written = os.write(self.fd, payload)
            return written == len(payload)
        except (BlockingIOError, OSError):
            return False

    def _robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except Exception:
            return None
        t = transform.transform.translation
        return Pose2D(t.x, t.y, _yaw_from_quaternion(transform.transform.rotation))

    def _plan(self, now):
        if self.local_plan is not None and now - self.local_rx <= 1.0:
            points = self._plan_in_map(*self.local_plan)
            if points:
                return points, "local"
        if (self.global_plan is not None and
                now - self.global_rx <= self.plan_timeout):
            points = self._plan_in_map(*self.global_plan)
            if points:
                return points, "global"
        return None, "stale"

    def _plan_in_map(self, frame, points):
        """Express both the map-frame global plan and odom-frame local plan
        in the map frame before comparing them with the robot pose."""
        if not points:
            return None
        if not frame or frame == self.map_frame:
            return points
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
        except Exception:
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        converted = []
        for x, y in points:
            rx, ry = _rotate_xy(q, x, y)
            converted.append((t.x + rx, t.y + ry))
        return converted

    def _publish_state(self, now, state, decision, robot, target, reason):
        if (now - self.last_log >= 0.2 or state != self.last_state
                or self.guard_state != self.last_guard_state):
            report = self.corridor_report
            payload = {
                "state": state,
                "reason": reason,
                "plan": self.plan_name,
                "scan_right": bool(decision.scan_right) if decision else False,
                "demand_deg": round(decision.demand_deg, 2) if decision else None,
                "joint_deg": round(math.degrees(self.joint_yaw), 2)
                if self.joint_yaw is not None else None,
                "offset_cmd_deg": round(math.degrees(self.offset_cmd), 2)
                if self.offset_cmd is not None else None,
                "target_world_deg": round(math.degrees(target), 2)
                if target is not None else None,
                "wanted_offset_deg": round(math.degrees(self.wanted_offset), 2)
                if self.wanted_offset is not None else None,
                "pose": [round(robot.x, 3), round(robot.y, 3),
                         round(math.degrees(robot.yaw), 1)] if robot else None,
                "status_age_s": round(now - self.status_rx, 3),
                "joint_age_s": round(now - self.joint_rx, 3),
                "guard_open": bool(self.guard_open),
                "guard_state": self.guard_state,
                "guard_reason": self.guard_reason,
                "cmd_forwarded": bool(self.gated_forwarded),
                "cmd_age_s": round(now - self.controller_cmd_rx, 3)
                if self.controller_cmd is not None else None,
                "cloud_age_s": round(now - self.cloud_rx, 3)
                if self.cloud_observation is not None else None,
                "cloud_frames": self.cloud_frames,
                "cloud_errors": self.cloud_errors,
                "corridor_status": report.status if report is not None else "unavailable",
                "corridor_samples": report.samples if report is not None else 0,
                "blocked_samples": report.blocked_samples if report is not None else 0,
                "unobserved_samples": report.unobserved_samples if report is not None else 0,
                "visibility_hold": bool(self.visibility_right_latched),
                "scan_verified": bool(self.scan_verified),
                "scan_frames": self.accum_frames,
            }
            self.status_pub.publish(String(data=json.dumps(payload)))
            self.last_state = state
            self.last_guard_state = self.guard_state
            self.last_log = now

    def _tick(self):
        now = time.monotonic()
        self._read_status(now)
        decision = None
        robot = None
        target = None
        state = "idle"
        reason = ""
        enabled = bool(self.get_parameter("enabled").value)
        cloud_fresh = (self.cloud_observation is not None
                       and now - self.cloud_rx <= self.cloud_timeout)

        path, plan_name = self._plan(now)
        self.plan_name = plan_name
        if path is not None:
            robot = self._robot_pose()
            if robot is not None:
                try:
                    decision = self.scheduler.update(path, robot, now)
                except ValueError as exc:
                    reason = "invalid-plan"
                    self.get_logger().warning("scan scheduler rejected path: %s" % exc)
        self.corridor_samples = np.empty((0, 2))
        self.corridor_report = None
        if path is not None and robot is not None and decision is not None:
            samples, corridor_status = route_corridor(path, robot, self.visibility)
            self.corridor_samples = samples
            if corridor_status == "ok":
                observation = self.cloud_observation if cloud_fresh else None
                self.corridor_report = evaluate_corridor(
                    samples, observation, self.visibility)
            else:
                self.corridor_report = CorridorReport(corridor_status, 0, 0, 0)
        fresh = (
            self.fd is not None and self.sp_status is not None and
            now - self.status_rx <= self.status_timeout and
            self.joint_yaw is not None and
            now - self.joint_rx <= self.joint_timeout and
            self.state_valid and now - self.valid_rx <= self.joint_timeout and
            robot is not None and decision is not None)

        if not enabled or not fresh:
            if not enabled:
                reason = "disabled"
            elif self.fd is None:
                reason = "no-sp-proxy"
            elif self.sp_status is None or now - self.status_rx > self.status_timeout:
                reason = "stale-sp-status"
            elif (self.joint_yaw is None or now - self.joint_rx > self.joint_timeout
                  or not self.state_valid or now - self.valid_rx > self.joint_timeout):
                reason = "invalid-gimbal-feedback"
            elif decision is None:
                reason = "no-plan-or-pose"
            # A release is only needed after this node has taken control.
            if self.active_output or self.release_left > 0:
                if self.release_left <= 0:
                    self.release_left = self.release_frames
                if self._write(pack_release()):
                    self.release_left -= 1
                else:
                    self.release_left = 1
            self.active_output = False
            self.offset_cmd = None
            self.wanted_offset = None
            self.last_tick = None
            self._reset_visibility_state()
            if not enabled:
                self.guard_open = True
                self.guard_state = "pass-through"
                self.guard_reason = "scanner-disabled"
                self._publish_guard_cmd(now, True)
            else:
                self.guard_open = False
                self.guard_state = "fault"
                self.guard_reason = reason
                self._publish_guard_cmd(now, False)
            state = "released" if self.release_left > 0 else "idle"
            self._publish_state(now, state, decision, robot, None, reason)
            return

        # Gracefully release after any stale interval before reacquiring.
        if self.release_left > 0:
            if self._write(pack_release()):
                self.release_left -= 1
            self.active_output = False
            self.offset_cmd = None
            self.wanted_offset = None
            self._reset_visibility_state()
            self.guard_open = False
            self.guard_state = "fault"
            self.guard_reason = "sp-reacquire-wait"
            self._publish_guard_cmd(now, False)
            self._publish_state(now, "releasing", decision, robot, None,
                                "reacquire-wait")
            return

        report = self.corridor_report
        self._update_visibility_latch(now, decision, report, cloud_fresh)
        need_right = bool(decision.scan_right or self.visibility_right_latched)
        if not need_right:
            self._reset_scan_progress()
        elif self.scan_verified and (
                not cloud_fresh or report is None or report.status != "clear"):
            self._reset_scan_progress()
        if need_right and not self.scan_verified and self.scan_started_at is None:
            self.scan_started_at = now

        wanted = self.scheduler.right_scan_offset if need_right else 0.0
        self.wanted_offset = wanted
        if not self.active_output:
            # Start from measured joint angle so the first command holds the
            # current gimbal pose and then ramps smoothly to the scheduler set.
            self.active_output = True
            self.offset_cmd = self.joint_yaw
            self.last_tick = now
        dt = min(0.2, max(0.0, now - self.last_tick)) if self.last_tick else 0.0
        self.last_tick = now
        self.offset_cmd = approach_offset(self.offset_cmd, wanted,
                                          self.max_scan_rate * dt)
        target = target_world_yaw(self.sp_status.yaw, self.joint_yaw,
                                  self.offset_cmd)
        try:
            command = pack_command(target, self.sp_status.pitch,
                                   mode=SP_COMMAND_MODE_CONTROL)
        except ValueError as exc:
            reason = "invalid-command"
            self.get_logger().warning(str(exc))
            self.active_output = False
            self.release_left = max(1, self.release_frames)
            self.offset_cmd = None
            self.wanted_offset = None
            self._reset_visibility_state()
            self.guard_open = False
            self.guard_state = "fault"
            self.guard_reason = reason
            self._publish_guard_cmd(now, False)
            self._publish_state(now, "fault", decision, robot, None, reason)
            return
        if not self._write(command):
            reason = "sp-write-failed"
            self.active_output = False
            self.release_left = max(1, self.release_frames)
            self.offset_cmd = None
            self.wanted_offset = None
            self._reset_visibility_state()
            self.guard_open = False
            self.guard_state = "fault"
            self.guard_reason = reason
            self._publish_guard_cmd(now, False)
            self._publish_state(now, "fault", decision, robot, target, reason)
            return

        gate_open = False
        if not cloud_fresh:
            guard_state = "fault"
            guard_reason = "stale-or-missing-lidar-cloud"
            self._reset_accumulation()
        elif not need_right:
            if report is None:
                guard_state = "fault"
                guard_reason = "no-corridor-report"
            elif report.status == "clear":
                gate_open = True
                guard_state = "monitor"
                guard_reason = "forward-corridor-clear"
            elif report.status == "no-route":
                gate_open = True
                guard_state = "route-finished"
                guard_reason = "no-forward-corridor-required"
            elif report.status == "blocked":
                guard_state = "blocked"
                guard_reason = "obstacle-in-forward-corridor"
            elif report.status == "unobserved":
                guard_state = "unverified"
                guard_reason = "forward-corridor-unobserved"
            elif report.status == "off-path":
                guard_state = "off-path"
                guard_reason = "robot-outside-planned-path"
            else:
                guard_state = "unverified"
                guard_reason = "unknown-corridor-status"
        elif self.scan_verified:
            if report is not None and report.status == "clear":
                gate_open = True
                guard_state = "scan-go"
                guard_reason = "corridor-clear-after-scan"
            else:
                self._reset_scan_progress()
                guard_state = "unverified"
                guard_reason = "verified-evidence-lost"
        else:
            # Rotate first, wait for the chassis to stop and the joint to
            # settle, then accumulate fresh rays at the right-scan heading.
            if self.guard_last_pose is None:
                self.stationary_since = now
            else:
                moved = math.hypot(robot.x - self.guard_last_pose.x,
                                   robot.y - self.guard_last_pose.y)
                turned = abs(wrap_angle(robot.yaw - self.guard_last_pose.yaw))
                if moved > 0.03 or turned > 0.025:
                    self.stationary_since = now
            self.guard_last_pose = robot
            angle_error = abs(wrap_angle(self.joint_yaw - wanted))
            if angle_error <= self.scan_angle_tolerance:
                if self.angle_ok_since is None:
                    self.angle_ok_since = now
            else:
                self.angle_ok_since = None
            stable_since = (max(self.stationary_since, self.angle_ok_since)
                            if self.stationary_since is not None
                            and self.angle_ok_since is not None else None)
            stable = (stable_since is not None
                      and now - stable_since >= self.scan_stop_stable)
            if now - self.scan_started_at > self.scan_max_wait:
                guard_state = "unverified"
                guard_reason = "scan-timeout-without-clear-evidence"
                self._reset_accumulation()
            elif not stable:
                guard_state = "scan-rotate"
                guard_reason = ("waiting-for-gimbal-angle"
                                if self.angle_ok_since is None
                                else "waiting-for-chassis-stop")
                self._reset_accumulation()
            else:
                if self.settle_started_at is None:
                    self.settle_started_at = now
                    self.accumulator = None
                    self.accum_frames = 0
                    self.accumulating = True
                elapsed = now - self.settle_started_at
                if elapsed < self.scan_settle:
                    guard_state = "scan-settle"
                    guard_reason = "waiting-for-dwell"
                elif self.accumulator is None or self.accum_frames < self.scan_min_frames:
                    guard_state = "scan-settle"
                    guard_reason = "waiting-for-cloud-frames"
                else:
                    accumulated = evaluate_corridor(
                        self.corridor_samples, self.accumulator, self.visibility)
                    if accumulated.status == "clear":
                        self.scan_verified = True
                        self.accumulating = False
                        gate_open = True
                        guard_state = "scan-go"
                        guard_reason = "corridor-clear-after-scan"
                    elif accumulated.status == "blocked":
                        guard_state = "blocked"
                        guard_reason = "obstacle-found-during-scan"
                        self._reset_accumulation()
                    elif now - self.scan_started_at >= self.scan_max_wait:
                        guard_state = "unverified"
                        guard_reason = "scan-timeout-coverage-incomplete"
                        self._reset_accumulation()
                    else:
                        guard_state = "scan-settle"
                        guard_reason = "accumulating-coverage"
                        self.accumulating = True

        self.guard_open = gate_open
        self.guard_state = guard_state
        self.guard_reason = guard_reason
        self._publish_guard_cmd(now, gate_open)
        self._publish_state(now, "scan-right" if need_right else "hold",
                            decision, robot, target, decision.reason)

    def destroy_node(self):
        if self.active_output:
            self._write(pack_release())
        self._close_proxy()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GimbalScanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
