"""Publish gimbal TF frames from validated chassis joint feedback.

Radar can follow yaw only or both yaw and pitch; the pitch frame is published
only when gimbal.lidar_follows_pitch is true.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
import yaml
from .geometry import validate_mounting
from .gimbal import JointStateTracker, message_stamp_ns


class GimbalTfBridge(Node):
    def __init__(self):
        super().__init__('gimbal_tf_bridge')
        with open(self.declare_parameter('mounting_config', '').value, encoding='utf-8') as stream:
            self.mounting = validate_mounting(yaml.safe_load(stream))
        if self.mounting.fixed:
            raise ValueError('gimbal_tf_bridge requires fixed_gimbal: false in mounting config')
        timeout = self.declare_parameter('gimbal_timeout', 0.3).value
        joint_topic = self.declare_parameter(
            'gimbal_joint_state_topic', 'gimbal_joint_state').value
        valid_topic = self.declare_parameter(
            'gimbal_state_valid_topic', 'gimbal_state_valid').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.yaw_frame = self.declare_parameter('yaw_frame', 'gimbal_yaw').value
        self.pitch_frame = self.declare_parameter('pitch_frame', 'gimbal_pitch').value
        self.tracker = JointStateTracker(
            self.mounting.yaw_joint, self.mounting.pitch_joint, timeout)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(JointState, joint_topic, self.joint_state,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, valid_topic, self.gimbal_valid, 10)

    def gimbal_valid(self, msg):
        self.tracker.on_valid(msg, time.monotonic())

    def joint_state(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        now = time.monotonic()
        if not self.tracker.on_joint(msg, now_ns, now):
            return
        sample = self.tracker.sample_at(message_stamp_ns(msg), now_ns, now)
        if sample is None:
            return
        yaw, pitch = sample
        yaw_transform = TransformStamped()
        yaw_transform.header.stamp = msg.header.stamp
        yaw_transform.header.frame_id = self.base_frame
        yaw_transform.child_frame_id = self.yaw_frame
        yaw_transform.transform.translation.x, yaw_transform.transform.translation.y, \
            yaw_transform.transform.translation.z = map(float, self.mounting.yaw_pivot)
        yaw_transform.transform.rotation.z = math.sin(yaw / 2.)
        yaw_transform.transform.rotation.w = math.cos(yaw / 2.)
        transforms = [yaw_transform]
        if self.mounting.lidar_follows_pitch:
            pitch_transform = TransformStamped()
            pitch_transform.header.stamp = msg.header.stamp
            pitch_transform.header.frame_id = self.yaw_frame
            pitch_transform.child_frame_id = self.pitch_frame
            pitch_transform.transform.translation.x, pitch_transform.transform.translation.y, \
                pitch_transform.transform.translation.z = map(float, self.mounting.pitch_pivot)
            pitch_transform.transform.rotation.y = math.sin(pitch / 2.)
            pitch_transform.transform.rotation.w = math.cos(pitch / 2.)
            transforms.append(pitch_transform)
        self.tf.sendTransform(transforms)


def main():
    rclpy.init()
    node = GimbalTfBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
