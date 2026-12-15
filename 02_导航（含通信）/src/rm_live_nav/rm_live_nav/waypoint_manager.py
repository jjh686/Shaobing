"""Record current poses to CSV and send CSV waypoints to Nav2 through-poses."""
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from .waypoints import append_waypoint_csv, read_waypoints


class WaypointManager(Node):
    def __init__(self):
        super().__init__('waypoint_manager')
        self.declare_parameter('waypoint_file', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('action_wait_sec', 2.0)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.active = False
        self.goal_handle = None
        self.last_feedback_log = 0.
        self.create_service(Trigger, 'record_waypoint', self.record_waypoint)
        self.create_service(Trigger, 'start_waypoint_through', self.start_through)
        self.active_pub = self.create_publisher(Bool, 'live/waypoint_active', 1)
        self.create_timer(0.1, self.publish_activity)

    def publish_activity(self):
        self.active_pub.publish(Bool(data=self.active))

    def set_active(self, value):
        self.active = bool(value)
        self.publish_activity()

    def waypoint_file(self):
        value = self.get_parameter('waypoint_file').value
        return value.strip() if isinstance(value, str) else ''

    def record_waypoint(self, request, response):
        path = self.waypoint_file()
        if not path:
            response.success = False
            response.message = 'Waypoint file not specified'
            return response
        frame_id = str(self.get_parameter('frame_id').value)
        base_frame = str(self.get_parameter('base_frame').value)
        try:
            transform = self.tf_buffer.lookup_transform(
                frame_id, base_frame, Time(), timeout=Duration(seconds=0.2))
        except Exception as error:
            response.success = False
            response.message = f'TF {frame_id} <- {base_frame} unavailable: {error}'
            return response
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        try:
            waypoint = append_waypoint_csv(
                path, translation.x, translation.y, translation.z,
                rotation.x, rotation.y, rotation.z, rotation.w)
        except (OSError, ValueError) as error:
            response.success = False
            response.message = f'Failed to record waypoint: {error}'
            return response
        response.success = True
        response.message = f'Recorded waypoint {waypoint.id} to {path}'
        self.get_logger().info(response.message)
        return response

    def start_through(self, request, response):
        if self.active:
            response.success = False
            response.message = 'A waypoint action is already active'
            return response
        path = self.waypoint_file()
        if not path:
            response.success = False
            response.message = 'Waypoint file not specified'
            return response
        try:
            waypoints = read_waypoints(path)
        except (OSError, ValueError) as error:
            response.success = False
            response.message = f'Failed to load waypoints from file: {error}'
            return response
        if not waypoints:
            response.success = False
            response.message = 'Failed to load waypoints from file: no waypoints'
            return response
        wait_sec = self.get_parameter('action_wait_sec').value
        if not self.client.wait_for_action_server(timeout_sec=max(0., float(wait_sec))):
            response.success = False
            response.message = 'Nav2 navigate_through_poses action server not available'
            return response
        frame_id = str(self.get_parameter('frame_id').value)
        stamp = self.get_clock().now().to_msg()
        goal = NavigateThroughPoses.Goal()
        for waypoint in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.header.stamp = stamp
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
                waypoint.x, waypoint.y, waypoint.z)
            pose.pose.orientation.x, pose.pose.orientation.y, \
                pose.pose.orientation.z, pose.pose.orientation.w = (
                    waypoint.qx, waypoint.qy, waypoint.qz, waypoint.qw)
            goal.poses.append(pose)
        self.set_active(True)
        try:
            future = self.client.send_goal_async(goal, feedback_callback=self.feedback)
        except Exception as error:
            self.set_active(False)
            response.success = False
            response.message = f'Failed to send waypoint goal: {error}'
            return response
        future.add_done_callback(self.goal_response)
        response.success = True
        response.message = f'Poses sent to Nav2 (navigate through): {len(waypoints)} waypoints'
        self.get_logger().info(response.message)
        return response

    def goal_response(self, future):
        try:
            goal_handle = future.result()
        except Exception as error:
            self.set_active(False)
            self.get_logger().error(f'NavigateThroughPoses goal request failed: {error}')
            return
        if not goal_handle.accepted:
            self.set_active(False)
            self.get_logger().error('NavigateThroughPoses goal was rejected by Nav2')
            return
        self.goal_handle = goal_handle
        self.get_logger().info('NavigateThroughPoses goal accepted by Nav2')
        goal_handle.get_result_async().add_done_callback(self.result_callback)

    def feedback(self, feedback_message):
        now = time.monotonic()
        if now - self.last_feedback_log < 1.0:
            return
        self.last_feedback_log = now
        feedback = feedback_message.feedback
        self.get_logger().info(
            f'Waypoint route remaining: {feedback.distance_remaining:.2f} m, '
            f'poses left: {feedback.number_of_poses_remaining}')

    def result_callback(self, future):
        try:
            result = future.result()
            self.get_logger().info(f'NavigateThroughPoses finished with status {result.status}')
        except Exception as error:
            self.get_logger().error(f'NavigateThroughPoses result failed: {error}')
        finally:
            self.set_active(False)
            self.goal_handle = None


def main():
    rclpy.init()
    node = WaypointManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
