"""Latch off on stale sensors, pose, faults or near obstacles. Never auto-enable USB."""
import math
import time
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import JointState, PointCloud2, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from .geometry import quaternion_matrix
from .gimbal import JointStateTracker


class MotionGate(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__('motion_gate', parameter_overrides=parameter_overrides)
        self.goal_owner = self.declare_parameter(
            'goal_owner', 'exploration', ParameterDescriptor(read_only=True)).value
        activity_topics = {'exploration': 'live/exploration_active',
                           'decision': '/decision2027/navigation_active'}
        if self.goal_owner not in activity_topics:
            raise ValueError('goal_owner must be exploration or decision')
        self.armed = False
        self.activity = (False, 0.)
        self.waypoint_activity = (False, 0.)
        self.waypoint_editor_activity = (False, 0.)
        self.received = {}
        self.source_stamps = {}
        self.command = None
        self.diagnostic = None
        self.level_pose = False
        self.position = None
        self.start_position = None
        self.radius = float(self.declare_parameter('stop_radius', 0.7).value)
        self.max_travel_radius = float(self.declare_parameter('max_travel_radius', 3.0).value)
        self.static_map = bool(self.declare_parameter('static_map', False).value)
        self.map_loaded = False
        self.obstacle = self.radius > 0.0
        self.obstacle_min_points = int(self.declare_parameter('obstacle_min_points', 4).value)
        self.obstacle_empty_frames = int(self.declare_parameter('obstacle_empty_frames', 3).value)
        if self.obstacle_min_points < 1 or self.obstacle_empty_frames < 1:
            raise ValueError('obstacle_min_points and obstacle_empty_frames must be >= 1')
        self.empty_scan_streak = 0
        self.max_linear_speed = float(self.declare_parameter('max_linear_speed', 0.1).value)
        self.max_angular_speed = float(self.declare_parameter('max_angular_speed', 0.25).value)
        if (not math.isfinite(self.max_linear_speed) or self.max_linear_speed <= 0.0 or
                not math.isfinite(self.max_angular_speed) or self.max_angular_speed <= 0.0):
            raise ValueError('max_linear_speed and max_angular_speed must be finite and positive')
        self.chassis_mode_topic = self.declare_parameter(
            'chassis_mode_topic', '/decision2027/chassis_mode_request',
            ParameterDescriptor(read_only=True)).value
        self.spin_angular_speed = float(
            self.declare_parameter('spin_angular_speed', 0.25).value)
        self.chassis_mode_timeout = float(
            self.declare_parameter('chassis_mode_timeout', 0.5).value)
        if not math.isfinite(self.spin_angular_speed) or self.spin_angular_speed < 0.0:
            raise ValueError('spin_angular_speed must be finite and non-negative')
        if not math.isfinite(self.chassis_mode_timeout) or self.chassis_mode_timeout <= 0.0:
            raise ValueError('chassis_mode_timeout must be finite and positive')
        self.chassis_mode = ('normal', 0., None)
        self.require_gimbal_state = self.declare_parameter(
            'require_gimbal_state', False, ParameterDescriptor(read_only=True)).value
        yaw_joint = self.declare_parameter('yaw_joint', 'gimbal_yaw_joint').value
        pitch_joint = self.declare_parameter('pitch_joint', 'gimbal_pitch_joint').value
        lidar_follows_pitch = self.declare_parameter('lidar_follows_pitch', True).value
        gimbal_timeout = self.declare_parameter('gimbal_timeout', 1.0).value
        self.joint_tracker = None
        if self.require_gimbal_state:
            joint_topic = self.declare_parameter(
                'gimbal_joint_state_topic', 'gimbal_joint_state').value
            valid_topic = self.declare_parameter(
                'gimbal_state_valid_topic', 'gimbal_state_valid').value
            self.joint_tracker = JointStateTracker(
                yaw_joint, pitch_joint if lidar_follows_pitch else None, gimbal_timeout)
            self.create_subscription(JointState, joint_topic, self.gimbal_joint,
                                     qos_profile_sensor_data)
            self.create_subscription(Bool, valid_topic, self.gimbal_valid, 10)
        self.output = self.create_publisher(TwistStamped, 'live/cmd_vel', 1)
        self.ready_pub = self.create_publisher(Bool, 'live/navigation_ready', 1)
        self.owner_pub = self.create_publisher(
            String, 'live/navigation_owner',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.frame_pub = self.create_publisher(Bool, 'frame_ready', 1)
        self.state_pub = self.create_publisher(String, 'live/motion_state', 1)
        self.create_subscription(PointCloud2, 'livox/lidar/pointcloud', lambda msg: self.mark('raw_cloud', msg, bool(msg.width*msg.height)), qos_profile_sensor_data)
        self.create_subscription(Odometry, 'live/odometry', self.odom, 5)
        self.create_subscription(LaserScan, 'live/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, 'map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(DiagnosticArray, 'diagnostics', self.diagnose, 5)
        self.create_subscription(Twist, 'live/cmd_vel_raw', self.cmd, 1)
        self.create_subscription(Bool, activity_topics[self.goal_owner], self.active, 1)
        self.create_subscription(Bool, 'live/waypoint_active', self.waypoint_active, 1)
        self.create_subscription(
            Bool, 'live/waypoint_editor_active', self.waypoint_editor_active, 1)
        if self.goal_owner == 'decision':
            self.create_subscription(
                String, self.chassis_mode_topic, self.on_chassis_mode, 1)
        self.create_service(SetBool, 'motion_gate/set_enabled', self.enable)
        self.watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self.tick, clock=self.watchdog_clock)
        self.create_timer(0.2, self.publish_owner, clock=self.watchdog_clock)
        self.last_reason = None

    def on_map(self, msg):
        valid = bool(msg.data) and msg.header.frame_id == 'map'
        if self.static_map:
            if valid:
                self.map_loaded = True
                self.received['map'] = time.monotonic()
            return
        self.mark('map', msg, valid)

    def mark(self, name, msg, valid=True):
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp)*1e-9
        if valid and -0.05 <= age <= (3. if name == 'map' else 0.3) and stamp > self.source_stamps.get(name, 0):
            self.received[name] = time.monotonic()
            self.source_stamps[name] = stamp
            return True
        return False

    def gimbal_valid(self, msg):
        if self.joint_tracker is not None:
            self.joint_tracker.on_valid(msg, time.monotonic())

    def gimbal_joint(self, msg):
        if self.joint_tracker is not None:
            self.joint_tracker.on_joint(
                msg, self.get_clock().now().nanoseconds, time.monotonic())

    def gimbal_healthy(self):
        if not self.require_gimbal_state:
            return True
        return self.joint_tracker is not None and self.joint_tracker.fresh(
            self.get_clock().now().nanoseconds, time.monotonic())

    def odom(self, msg):
        q = msg.pose.pose.orientation
        try:
            rot = quaternion_matrix([q.x, q.y, q.z, q.w])
            values = [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z,
                      msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z]
            valid = np.isfinite(values).all() and msg.header.frame_id == 'camera_init' and msg.child_frame_id == 'base_footprint'
            if self.mark('odom', msg, valid):
                self.level_pose = rot[2, 2] > math.cos(0.15)
                self.position = np.array(values[:2])
        except ValueError:
            self.level_pose = False

    def scan(self, msg):
        valid = (msg.header.frame_id == 'base_footprint' and len(msg.ranges) > 10
                 and math.isfinite(msg.range_min) and msg.range_min >= 0)
        if self.mark('scan', msg, valid):
            if self.radius <= 0.0:
                self.empty_scan_streak = 0
                self.obstacle = False
                return
            ranges = np.asarray(msg.ranges)
            finite = ranges[np.isfinite(ranges) & (ranges >= msg.range_min)]
            if not len(finite):
                self.empty_scan_streak += 1
                if self.empty_scan_streak >= self.obstacle_empty_frames:
                    self.obstacle = True
            else:
                self.empty_scan_streak = 0
                self.obstacle = int((finite < self.radius).sum()) >= self.obstacle_min_points

    def diagnose(self, msg):
        for status in msg.status:
            if status.name == '/chassis_comm':
                self.diagnostic = status
                self.received['diagnostics'] = time.monotonic()

    def cmd(self, msg):
        values = [msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z]
        if all(math.isfinite(value) for value in values) and not any(values[i] for i in (2, 3, 4)):
            self.command = (msg, time.monotonic(), self.get_clock().now().to_msg())

    def active(self, msg):
        self.activity = (msg.data, time.monotonic())

    def waypoint_active(self, msg):
        self.waypoint_activity = (msg.data, time.monotonic())

    def waypoint_editor_active(self, msg):
        self.waypoint_editor_activity = (msg.data, time.monotonic())

    def on_chassis_mode(self, msg):
        mode = msg.data.strip().lower()
        if mode in ('normal', 'spin'):
            self.chassis_mode = (mode, time.monotonic(), self.get_clock().now().to_msg())

    def health(self):
        now = time.monotonic()
        for name, ttl in [('raw_cloud', .3), ('odom', .3), ('scan', .3), ('map', 3.), ('diagnostics', 1.5)]:
            if name == 'map' and self.static_map:
                if not self.map_loaded:
                    return 'stale map'
                continue
            if now-self.received.get(name, 0.) > ttl:
                return 'stale '+name
        if not self.gimbal_healthy():
            return 'stale gimbal joint state or invalid gimbal'
        if not self.level_pose:
            return 'chassis pose is tilted; verify mounting'
        if self.radius > 0.0 and self.obstacle:
            return 'near obstacle or no usable scan returns'
        if (self.max_travel_radius > 0.0 and self.start_position is not None and
                self.position is not None and
                np.linalg.norm(self.position-self.start_position) > self.max_travel_radius):
            return f'{self.max_travel_radius:g} m commissioning boundary reached'
        values = {item.key: item.value for item in self.diagnostic.values}
        if self.diagnostic.level not in (0, b'\x00') or values.get('fault_mask') != '0':
            return 'chassis not READY or fault != 0'
        return ''

    def enable(self, request, response):
        if request.data:
            self.start_position = None
        reason = self.health() if request.data else ''
        self.armed = request.data and not reason
        if self.armed:
            self.start_position = self.position.copy()
        self.command = None
        response.success = not reason
        response.message = reason or (
            f'Gate enabled; enable chassis and start {self.goal_owner} separately'
            if self.armed else 'Gate disabled')
        return response

    def publish_owner(self):
        self.owner_pub.publish(String(data=self.goal_owner))

    def tick(self):
        now = time.monotonic()
        reason = self.health()
        if self.armed and self.activity[0] and now-self.activity[1] >= .3:
            reason = f'stale {self.goal_owner} heartbeat'
        if self.armed and self.waypoint_activity[0] and now-self.waypoint_activity[1] >= .3:
            reason = 'stale waypoint heartbeat'
        if (self.armed and self.waypoint_editor_activity[0] and
                now-self.waypoint_editor_activity[1] >= .3):
            reason = 'stale waypoint editor heartbeat'
        if reason:
            self.command = None
            diag_vals = {} if self.diagnostic is None else {v.key: v.value for v in self.diagnostic.values}
            if (diag_vals.get('fault_mask') not in (None, '0')) or (reason.startswith('stale ') and 'heartbeat' in reason):
                self.armed = False
        # Frame health is independent of arming, so a disabled chassis can handshake.
        # Chassis diagnostics depend on frame_ready, so exclude that circular gate.
        map_ok = self.map_loaded if self.static_map else (now-self.received.get('map', 0.) < 3.)
        frame_ready = (self.level_pose and self.gimbal_healthy() and map_ok and all(
            now-self.received.get(k, 0.) < ttl
            for k, ttl in [('raw_cloud', .3), ('odom', .3), ('scan', .3)]))
        self.frame_pub.publish(Bool(data=bool(frame_ready)))
        values = {} if self.diagnostic is None else {v.key: v.value for v in self.diagnostic.values}
        ready = self.armed and not reason and values.get('enabled') == 'true'
        self.ready_pub.publish(Bool(data=ready))
        output = TwistStamped()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = 'base_footprint'
        active = (
            (self.activity[0] and now - self.activity[1] < .3) or
            (self.waypoint_activity[0] and now - self.waypoint_activity[1] < .3) or
            (self.waypoint_editor_activity[0] and
             now - self.waypoint_editor_activity[1] < .3))
        spin_requested = (
            self.goal_owner == 'decision' and self.spin_angular_speed > 0.0 and
            self.chassis_mode[0] == 'spin' and self.chassis_mode[2] is not None and
            now - self.chassis_mode[1] < self.chassis_mode_timeout)
        if ready and active and self.command and now - self.command[1] < .15:
            cmd, _, stamp = self.command
            scale = min(1., self.max_linear_speed/max(math.hypot(cmd.linear.x, cmd.linear.y), 1e-12))
            output.twist.linear.x, output.twist.linear.y = cmd.linear.x*scale, cmd.linear.y*scale
            output.twist.angular.z = (
                min(self.spin_angular_speed, self.max_angular_speed) if spin_requested
                else max(-self.max_angular_speed, min(self.max_angular_speed, cmd.angular.z)))
            output.header.stamp = stamp  # Never refresh an old controller command's timestamp.
        elif ready and spin_requested:
            output.twist.angular.z = min(self.spin_angular_speed, self.max_angular_speed)
            output.header.stamp = self.chassis_mode[2]
        self.output.publish(output)
        state = reason or ('enabled' if self.armed else 'disabled; manual enable required')
        if state != self.last_reason:
            self.get_logger().info(state)
            self.last_reason = state
        self.state_pub.publish(String(data=state))


def main():
    rclpy.init()
    node = MotionGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
