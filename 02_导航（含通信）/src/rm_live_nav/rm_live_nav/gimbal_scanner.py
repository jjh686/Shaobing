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

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
import tty

from .gimbal_sp import (SP_COMMAND_MODE_CONTROL, SpStatusParser,
                        pack_command, pack_release, target_world_yaw)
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
        self.declare_parameter("proxy_path", "/sp_proxy")
        self.declare_parameter("proxy_topic", "/sp_proxy")
        self.declare_parameter("local_plan_topic", "/local_plan")
        self.declare_parameter("global_plan_topic", "/plan")
        self.declare_parameter("joint_state_topic", "/gimbal_joint_state")
        self.declare_parameter("valid_topic", "/gimbal_state_valid")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("joint_name", "yaw")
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

        self.proxy_path = self.get_parameter("proxy_path").value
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

        self.scheduler = RouteBlindSpotScheduler(
            lookahead_min_m=float(self.get_parameter("lookahead_min_m").value),
            lookahead_max_m=float(self.get_parameter("lookahead_max_m").value),
            enter_right_deg=float(self.get_parameter("enter_right_deg").value),
            exit_right_deg=float(self.get_parameter("exit_right_deg").value),
            right_scan_offset_deg=float(
                self.get_parameter("right_scan_offset_deg").value),
            min_hold_s=float(self.get_parameter("min_hold_s").value),
            release_hold_s=float(self.get_parameter("release_hold_s").value),
            max_path_deviation_m=float(
                self.get_parameter("max_path_deviation_m").value))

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
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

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
        self.status_pub = self.create_publisher(String, "gimbal_scan_status", 10)
        self.timer = self.create_timer(1.0 / self.command_hz, self._tick)
        self.get_logger().info(
            "gimbal scanner ready; control is disabled unless enabled:=true")

    def _on_proxy(self, msg):
        if msg.data.strip() != self.proxy_path:
            return
        self._open_proxy()

    def _open_proxy(self):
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
        if now - self.last_log >= 0.2 or state != self.last_state:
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
                "pose": [round(robot.x, 3), round(robot.y, 3),
                         round(math.degrees(robot.yaw), 1)] if robot else None,
                "status_age_s": round(now - self.status_rx, 3),
                "joint_age_s": round(now - self.joint_rx, 3),
            }
            self.status_pub.publish(String(data=json.dumps(payload)))
            self.last_state = state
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
            self.last_tick = None
            state = "released" if self.release_left > 0 else "idle"
            self._publish_state(now, state, decision, robot, None, reason)
            return

        # Gracefully release after any stale interval before reacquiring.
        if self.release_left > 0:
            if self._write(pack_release()):
                self.release_left -= 1
            self.active_output = False
            self.offset_cmd = None
            self._publish_state(now, "releasing", decision, robot, None,
                                "reacquire-wait")
            return

        if not self.active_output:
            # Start from measured joint angle so the first command holds the
            # current gimbal pose and then ramps smoothly to the scheduler set.
            self.active_output = True
            self.offset_cmd = self.joint_yaw
            self.last_tick = now
        dt = min(0.2, max(0.0, now - self.last_tick)) if self.last_tick else 0.0
        self.last_tick = now
        wanted = decision.target_offset if decision.scan_right else 0.0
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
            self._publish_state(now, "fault", decision, robot, None, reason)
            return
        if not self._write(command):
            reason = "sp-write-failed"
            self.active_output = False
            self.release_left = max(1, self.release_frames)
            self.offset_cmd = None
            self._publish_state(now, "fault", decision, robot, target, reason)
            return
        self._publish_state(now, "scan-right" if decision.scan_right else "hold",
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
