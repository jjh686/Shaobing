"""Offline geometry and ROS gate regression checks. No serial port is opened."""
import math
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState, PointCloud2, LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from rm_live_nav.geometry import (JointHistory, base_from_imu, frontier_goal,
    outside_footprint, quaternion_matrix, rpy_matrix, validate_mounting, wrap_angle)
from rm_live_nav.motion_gate import MotionGate
from rm_live_nav.gimbal import JointStateTracker
from rm_live_nav.waypoints import append_waypoint_csv, read_waypoints


def mounting():
    return dict(configured=True, fixed_gimbal=True, footprint_confirmed=True,
        parent_frame='base_footprint', child_frame='front_mid360',
        translation_m=[-.044, -.04425, .39336], rotation_rpy_rad=[0., math.pi/4, math.pi/2],
        footprint_xy_m=[[.29666, .46458], [-.23234, .46458], [-.23234, -.18172], [.29666, -.18172]])


def dynamic_mounting():
    data = mounting()
    data['fixed_gimbal'] = False
    data['gimbal'] = dict(
        configured=True, yaw_joint='gimbal_yaw_joint', pitch_joint='gimbal_pitch_joint',
        yaw_pivot_m=[.1, -.2, .35], pitch_pivot_m=[.15, .05, .02],
        lidar_translation_m=[.02, .01, -.03], lidar_rotation_rpy_rad=[.1, -.2, .3])
    return data


def yaw_only_mounting():
    data = mounting()
    data['fixed_gimbal'] = False
    data['gimbal'] = dict(
        configured=True, lidar_follows_pitch=False, yaw_joint='gimbal_yaw_joint',
        yaw_pivot_m=[.1, -.2, .35], lidar_translation_m=[.02, .01, -.03],
        lidar_rotation_rpy_rad=[.1, -.2, .3])
    return data


class GeometryTests(unittest.TestCase):
    def test_unconfirmed_or_missing_mount_is_rejected(self):
        for field, value in [('configured', False), ('footprint_confirmed', False),
                             ('fixed_gimbal', False), ('translation_m', [None, 0., .39336]),
                             ('rotation_rpy_rad', [0., 0., float('nan')])]:
            data = mounting()
            data[field] = value
            with self.assertRaises(ValueError):
                validate_mounting(data)

    def test_reversed_polygon_is_rejected(self):
        data = mounting()
        data['footprint_xy_m'].reverse()
        with self.assertRaises(ValueError):
            validate_mounting(data)

    def test_unconfirmed_dynamic_gimbal_config_is_rejected(self):
        data = dynamic_mounting()
        data['gimbal']['configured'] = False
        with self.assertRaises(ValueError):
            validate_mounting(data)
        data = dynamic_mounting()
        data['gimbal']['yaw_joint'] = data['gimbal']['pitch_joint']
        with self.assertRaises(ValueError):
            validate_mounting(data)
        data = dynamic_mounting()
        data['gimbal']['yaw_pivot_m'] = [0., None, 0.]
        with self.assertRaises(ValueError):
            validate_mounting(data)

    def test_yaw_only_gimbal_geometry_ignores_pitch(self):
        mount = validate_mounting(yaw_only_mounting())
        self.assertFalse(mount.fixed)
        self.assertFalse(mount.lidar_follows_pitch)
        self.assertIsNone(mount.pitch_joint)
        self.assertIsNone(mount.pitch_pivot)
        yaw = .4
        translation, base_lidar = mount.base_lidar(yaw, 0.)
        for pitch in (-.8, .5, 1.2):
            other_t, other_r = mount.base_lidar(yaw, pitch)
            np.testing.assert_allclose(other_t, translation, atol=1e-12)
            np.testing.assert_allclose(other_r, base_lidar, atol=1e-12)
        yaw_r = rpy_matrix([0., 0., yaw])
        expected_t = mount.yaw_pivot + yaw_r @ mount.lidar_translation
        expected_r = yaw_r @ rpy_matrix(mount.lidar_rpy)
        np.testing.assert_allclose(translation, expected_t, atol=1e-12)
        np.testing.assert_allclose(base_lidar, expected_r, atol=1e-12)
        with self.assertRaises(ValueError):
            mount.base_lidar(float('nan'), 0.)
        data = yaw_only_mounting()
        data['gimbal']['lidar_follows_pitch'] = 'false'
        with self.assertRaises(ValueError):
            validate_mounting(data)
        data = yaw_only_mounting()
        data['gimbal']['yaw_pivot_m'] = [0., None, 0.]
        with self.assertRaises(ValueError):
            validate_mounting(data)

    def test_tilted_lidar_and_imu_lever_arm_recover_chassis_pose(self):
        mount = validate_mounting(mounting())
        translation, rpy = mount.base_lidar()
        base_lidar = rpy_matrix(rpy)
        imu_lidar_t = np.array([-.011, -.02329, .04412])
        imu_lidar_r = rpy_matrix([.1, -.2, .3])
        actual_base_r = rpy_matrix([0., 0., .7])
        actual_base_t = np.array([1., 2., .0])
        base_imu_r = base_lidar @ imu_lidar_r.T
        base_imu_t = translation - base_imu_r @ imu_lidar_t
        imu_r = actual_base_r @ base_imu_r
        imu_t = actual_base_t + actual_base_r @ base_imu_t
        recovered_r, recovered_t = base_from_imu(imu_r, imu_t, translation, base_lidar, imu_lidar_t, imu_lidar_r)
        np.testing.assert_allclose(recovered_r, actual_base_r, atol=1e-12)
        np.testing.assert_allclose(recovered_t, actual_base_t, atol=1e-12)

    def test_dynamic_gimbal_geometry_and_pose_recovery(self):
        mount = validate_mounting(dynamic_mounting())
        self.assertFalse(mount.fixed)
        yaw, pitch = .4, -.3
        translation, base_lidar = mount.base_lidar(yaw, pitch)
        yaw_r = rpy_matrix([0., 0., yaw])
        pitch_r = rpy_matrix([0., pitch, 0.])
        expected_r = (yaw_r @ pitch_r @ rpy_matrix(mount.lidar_rpy))
        expected_t = mount.yaw_pivot + yaw_r @ (
            mount.pitch_pivot + pitch_r @ mount.lidar_translation)
        np.testing.assert_allclose(base_lidar, expected_r, atol=1e-12)
        np.testing.assert_allclose(translation, expected_t, atol=1e-12)
        imu_lidar_t = np.array([-.011, -.02329, .04412])
        imu_lidar_r = rpy_matrix([.1, -.2, .3])
        actual_base_r = rpy_matrix([0., 0., .7])
        actual_base_t = np.array([1., 2., .0])
        base_imu_r = base_lidar @ imu_lidar_r.T
        base_imu_t = translation - base_imu_r @ imu_lidar_t
        imu_r = actual_base_r @ base_imu_r
        imu_t = actual_base_t + actual_base_r @ base_imu_t
        recovered_r, recovered_t = base_from_imu(
            imu_r, imu_t, translation, base_lidar, imu_lidar_t, imu_lidar_r)
        np.testing.assert_allclose(recovered_r, actual_base_r, atol=1e-12)
        np.testing.assert_allclose(recovered_t, actual_base_t, atol=1e-12)
        with self.assertRaises(ValueError):
            mount.base_lidar(float('nan'), 0.)

    def test_joint_history_interpolates_wrapped_yaw_and_rejects_gaps(self):
        history = JointHistory()
        self.assertIsNone(history.at(1_000_000_000))
        self.assertTrue(history.push(1_000_000_000, 3.0, .1))
        self.assertFalse(history.push(1_000_000_000, 0., 0.))
        self.assertTrue(history.push(2_000_000_000, -3.0, .2))
        self.assertFalse(history.push(1_500_000_000, 0., 0.))
        yaw, pitch = history.at(1_500_000_000)
        self.assertAlmostEqual(abs(yaw), math.pi)
        self.assertAlmostEqual(pitch, .15)
        self.assertIsNone(history.at(999_999_999))
        self.assertIsNone(history.at(2_000_000_001))
        self.assertEqual(history.latest, (-3.0, .2))
        self.assertAlmostEqual(wrap_angle(3 * math.pi), math.pi)

    def test_joint_tracker_holds_only_a_short_late_pose_window(self):
        tracker = JointStateTracker('yaw_joint', 'pitch_joint', timeout=.3, max_hold=.1)
        stamp_ns = 4_900_000_000
        joint = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)),
            name=['pitch_joint', 'yaw_joint'], position=[-.2, .4])
        tracker.on_valid(SimpleNamespace(data=True), 10.0)
        self.assertTrue(tracker.on_joint(
            joint, now_clock_ns=5_000_000_000, now_monotonic=10.0))
        self.assertEqual(
            tracker.sample_at(stamp_ns, 5_000_000_000, 10.0), (.4, -.2))
        self.assertEqual(
            tracker.sample_at(stamp_ns + 50_000_000, 5_000_000_000, 10.0), (.4, -.2))
        self.assertIsNone(
            tracker.sample_at(stamp_ns + 101_000_000, 5_000_000_000, 10.0))
        self.assertIsNone(
            tracker.sample_at(stamp_ns - 1, 5_000_000_000, 10.0))
        with self.assertRaises(ValueError):
            JointStateTracker('yaw_joint', 'pitch_joint', timeout=.3, max_hold=.4)

    def test_yaw_only_joint_tracker_uses_only_yaw(self):
        tracker = JointStateTracker('yaw_joint', None, timeout=.3, max_hold=.1)
        stamp_ns = 4_900_000_000
        joint = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(
                sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)),
            name=['yaw_joint'], position=[.4])
        tracker.on_valid(SimpleNamespace(data=True), 10.0)
        self.assertTrue(tracker.on_joint(
            joint, now_clock_ns=5_000_000_000, now_monotonic=10.0))
        self.assertEqual(
            tracker.sample_at(stamp_ns, 5_000_000_000, 10.0), (.4, 0.))
        joint.name, joint.position = ['pitch_joint'], [.2]
        self.assertFalse(tracker.on_joint(
            joint, now_clock_ns=5_000_000_000, now_monotonic=10.0))

    def test_vehicle_points_removed_but_external_obstacle_retained(self):
        mount = validate_mounting(mounting())
        polygon = mount.footprint
        self.assertEqual(outside_footprint(np.array([[0., 0.], [.2, .4], [.8, 0.], [0., -.8]]), polygon).tolist(), [False, False, True, True])

    def test_waypoint_csv_reads_editor_format_and_appends(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'nested' / 'waypoints.csv'
            first = append_waypoint_csv(path, 1., 2., 0., 0., 0., 0., 1.)
            second = append_waypoint_csv(path, 3., 4., .1, 0., 0., 0., 1.)
            self.assertEqual((first.id, second.id), (0, 1))
            rows = read_waypoints(path)
            self.assertEqual(len(rows), 2)
            self.assertEqual((rows[1].x, rows[1].y, rows[1].z), (3., 4., .1))
            self.assertAlmostEqual(rows[1].qw, 1.)
            path.write_text('id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command\n'
                            '7,1.5,-2,0,0,0,0,1,0\n\n', encoding='utf-8')
            rows = read_waypoints(path)
            self.assertEqual([(row.id, row.x, row.y) for row in rows], [(7, 1.5, -2.)])
            third = append_waypoint_csv(path, 0., 0., 0., 0., 0., 0., 1.)
            self.assertEqual(third.id, 8)
            with self.assertRaises(ValueError):
                append_waypoint_csv(path, 0., 0., 0., 0., 0., 0., 0.)

    def test_goal_uses_known_free_space_and_respects_rotated_map(self):
        cells = np.full((100, 100), -1)
        cells[10:90, 10:90] = 0
        origin = np.array([3., -5.])
        robot = np.array([5.05, 5.05]) @ rpy_matrix([0., 0., .7])[:2, :2].T + origin
        goal = frontier_goal(cells, .1, origin, .7, robot, .65, robot, 4.)
        self.assertIsNotNone(goal)
        local = (goal[0]-origin) @ rpy_matrix([0., 0., .7])[:2, :2]/.1
        self.assertEqual(cells[int(local[1]), int(local[0])], 0)
        self.assertLessEqual(np.linalg.norm(goal[0]-robot), 4.)

    def test_wall_blocks_unreachable_frontiers(self):
        cells = np.full((100, 100), 100)
        cells[10:90, 10:50] = 0  # sealed room with no unknown adjacency
        cells[:, 55:] = -1
        cells[10:90, 60:90] = 0
        robot = np.array([3., 5.])
        self.assertIsNone(frontier_goal(cells, .1, np.zeros(2), 0., robot, .65, robot, 20.))

    def test_too_narrow_and_blacklisted_frontiers_stop(self):
        cells = np.full((30, 30), -1)
        cells[13:17, :] = 0
        robot = np.array([1.5, 1.5])
        self.assertIsNone(frontier_goal(cells, .1, np.zeros(2), 0., robot, .65, robot, 3.))
        cells = np.full((100, 100), -1)
        cells[10:90, 10:90] = 0
        robot = np.array([5., 5.])
        self.assertIsNone(frontier_goal(cells, .1, np.zeros(2), 0., robot, .65, robot, .2))


class GateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.gate = MotionGate()
        self.populate()

    def tearDown(self):
        self.gate.destroy_node()

    def populate(self):
        stamp = self.gate.get_clock().now().to_msg()
        raw = PointCloud2()
        raw.header.stamp, raw.width, raw.height = stamp, 10, 1
        self.gate.mark('raw_cloud', raw)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'camera_init', 'base_footprint'
        odom.pose.pose.orientation.w = 1.
        self.gate.odom(odom)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, 'base_footprint'
        scan.range_min, scan.ranges = .1, [2.]*720
        self.gate.scan(scan)
        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id, grid.data = stamp, 'map', [0]*100
        self.gate.mark('map', grid)
        diagnostic = DiagnosticStatus(name='/chassis_comm', level=b'\x00',
            values=[KeyValue(key='fault_mask', value='0'), KeyValue(key='enabled', value='true')])
        self.gate.diagnose(DiagnosticArray(status=[diagnostic]))

    def arm(self):
        result = self.gate.enable(SetBool.Request(data=True), SetBool.Response())
        self.assertTrue(result.success, result.message)

    def test_defaults_stop_and_healthy_inputs_do_not_auto_arm(self):
        self.assertFalse(self.gate.armed)
        self.assertEqual(self.gate.health(), '')
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        topics = {sub.topic_name for sub in self.gate.subscriptions}
        self.assertIn('/live/exploration_active', topics)
        self.assertIn('/live/waypoint_active', topics)
        self.assertIn('/live/waypoint_editor_active', topics)

    def test_decision_owner_uses_its_own_heartbeat_and_preserves_interlocks(self):
        self.gate.destroy_node()
        self.gate = MotionGate(parameter_overrides=[Parameter('goal_owner', value='decision')])
        self.populate()
        activity_topics = {sub.topic_name for sub in self.gate.subscriptions}
        self.assertIn('/decision2027/navigation_active', activity_topics)
        self.assertNotIn('/live/exploration_active', activity_topics)
        self.assertTrue(self.gate.describe_parameter('goal_owner').read_only)
        self.assertFalse(self.gate.armed)

        owners, readiness, outputs = [], [], []
        self.gate.owner_pub = SimpleNamespace(publish=owners.append)
        self.gate.ready_pub = SimpleNamespace(publish=readiness.append)
        self.gate.output = SimpleNamespace(publish=outputs.append)
        self.gate.publish_owner()
        self.assertEqual(owners[-1].data, 'decision')
        self.arm()
        command = Twist()
        command.linear.x = .05
        self.gate.cmd(command)
        self.gate.tick()
        self.assertTrue(readiness[-1].data)
        self.assertEqual(outputs[-1].twist.linear.x, 0.)

        self.gate.active(Bool(data=True))
        self.gate.cmd(command)
        self.gate.tick()
        self.assertAlmostEqual(outputs[-1].twist.linear.x, .05)
        self.gate.activity = (True, time.monotonic() - 1.)
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        self.assertFalse(readiness[-1].data)
        self.assertEqual(outputs[-1].twist.linear.x, 0.)

    def test_stale_cloud_latches_off_until_manual_enable(self):
        self.arm()
        self.gate.received['raw_cloud'] -= 1.
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        self.populate()
        self.gate.tick()
        self.assertFalse(self.gate.armed)

    def test_fault_and_obstacle_latch_off(self):
        self.arm()
        self.gate.diagnostic.values[0].value = '1'
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        self.populate()
        self.arm()
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = self.gate.get_clock().now().to_msg(), 'base_footprint'
        scan.range_min, scan.ranges = .1, [.5]*720
        self.gate.scan(scan)
        self.gate.tick()
        self.assertFalse(self.gate.armed)

    def test_isolated_scan_noise_ignored_and_obstacle_keeps_frame_ready(self):
        frames = []
        self.gate.frame_pub = SimpleNamespace(publish=frames.append)
        self.arm()
        noise = LaserScan()
        noise.header.stamp, noise.header.frame_id = self.gate.get_clock().now().to_msg(), 'base_footprint'
        noise.range_min, noise.ranges = .1, [2.0]*718 + [0.55, 0.56]
        self.gate.scan(noise)
        self.gate.tick()
        self.assertTrue(self.gate.armed)
        self.assertTrue(frames[-1].data)
        obstacle = LaserScan()
        obstacle.header.stamp, obstacle.header.frame_id = self.gate.get_clock().now().to_msg(), 'base_footprint'
        obstacle.range_min, obstacle.ranges = .1, [2.0]*716 + [0.55]*4
        self.gate.scan(obstacle)
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        self.assertTrue(frames[-1].data)

    def test_timestamp_replay_cannot_refresh_sensor_watchdog(self):
        self.arm()
        replay = PointCloud2()
        stamp = self.gate.source_stamps['raw_cloud']
        replay.header.stamp.sec, replay.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        self.gate.received['raw_cloud'] -= 1.
        self.assertFalse(self.gate.mark('raw_cloud', replay))
        self.gate.tick()
        self.assertFalse(self.gate.armed)

    def test_invalid_orientation_and_wrong_frame_cannot_arm(self):
        self.gate.level_pose = False
        result = self.gate.enable(SetBool.Request(data=True), SetBool.Response())
        self.assertFalse(result.success)
        with self.assertRaises(ValueError):
            quaternion_matrix([0., 0., 0., 0.])

    def test_three_metre_limit_stops(self):
        self.arm()
        self.gate.position = np.array([3.1, 0.])
        self.gate.tick()
        self.assertFalse(self.gate.armed)

    def test_explorer_heartbeat_loss_requires_manual_rearming(self):
        self.arm()
        self.gate.activity = (True, time.monotonic()-1.)
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        self.gate.active(Bool(data=True))
        self.gate.tick()
        self.assertFalse(self.gate.armed)

    def test_activity_required_and_output_speed_is_limited(self):
        outputs = []
        self.gate.output = SimpleNamespace(publish=outputs.append)
        self.arm()
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = 1., 1., 2.
        self.gate.cmd(command)
        self.gate.tick()
        self.assertEqual(outputs[-1].twist.linear.x, 0.)
        self.gate.active(Bool(data=True))
        self.gate.cmd(command)
        self.gate.tick()
        out = outputs[-1]
        self.assertAlmostEqual(math.hypot(out.twist.linear.x, out.twist.linear.y), .1)
        self.assertEqual(out.twist.angular.z, .25)
        original_stamp = out.header.stamp
        self.gate.tick()
        self.assertEqual(outputs[-1].header.stamp, original_stamp)
        self.gate.command = (command, time.monotonic()-1., original_stamp)
        self.gate.tick()
        self.assertEqual(outputs[-1].twist.linear.x, 0.)

    def test_high_speed_gate_limits_are_configurable_and_bounded(self):
        self.gate.destroy_node()
        self.gate = MotionGate(parameter_overrides=[
            Parameter('max_linear_speed', value=0.30),
            Parameter('max_angular_speed', value=0.50)])
        self.populate()
        outputs = []
        self.gate.output = SimpleNamespace(publish=outputs.append)
        self.arm()
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = 1., 1., 2.
        self.gate.active(Bool(data=True))
        self.gate.cmd(command)
        self.gate.tick()
        out = outputs[-1]
        self.assertAlmostEqual(math.hypot(out.twist.linear.x, out.twist.linear.y), .30)
        self.assertEqual(out.twist.angular.z, .50)
        with self.assertRaises(ValueError):
            MotionGate(parameter_overrides=[Parameter('max_linear_speed', value=0.0)])

    def test_waypoint_activity_drives_gate_and_has_its_own_watchdog(self):
        outputs = []
        self.gate.output = SimpleNamespace(publish=outputs.append)
        self.arm()
        command = Twist()
        command.linear.x = .05
        self.gate.waypoint_active(Bool(data=True))
        self.gate.cmd(command)
        self.gate.tick()
        self.assertAlmostEqual(outputs[-1].twist.linear.x, .05)
        self.gate.waypoint_activity = (True, time.monotonic() - 1.)
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        self.assertEqual(outputs[-1].twist.linear.x, 0.)

    def test_waypoint_editor_activity_is_independent_from_manager_heartbeat(self):
        outputs = []
        self.gate.output = SimpleNamespace(publish=outputs.append)
        self.arm()
        command = Twist()
        command.linear.x = .05
        self.gate.waypoint_active(Bool(data=False))
        self.gate.waypoint_editor_active(Bool(data=True))
        self.gate.cmd(command)
        self.gate.tick()
        self.assertAlmostEqual(outputs[-1].twist.linear.x, .05)
        self.gate.waypoint_activity = (True, time.monotonic())
        self.gate.waypoint_editor_activity = (True, time.monotonic() - 1.)
        self.gate.cmd(command)
        self.gate.tick()
        self.assertFalse(self.gate.armed)
        self.assertEqual(outputs[-1].twist.linear.x, 0.)

    def test_dynamic_gimbal_joint_feedback_is_required(self):
        self.gate.destroy_node()
        self.gate = MotionGate(parameter_overrides=[
            Parameter('require_gimbal_state', value=True)])
        self.populate()
        self.assertIn('gimbal', self.gate.health())
        result = self.gate.enable(SetBool.Request(data=True), SetBool.Response())
        self.assertFalse(result.success)
        self.gate.gimbal_valid(Bool(data=True))
        joints = JointState()
        joints.header.stamp = self.gate.get_clock().now().to_msg()
        joints.name = ['gimbal_pitch_joint', 'gimbal_yaw_joint']
        joints.position = [.1, .2]
        self.gate.gimbal_joint(joints)
        self.assertEqual(self.gate.health(), '')
        self.arm()
        self.gate.tick()
        self.assertTrue(self.gate.armed)
        self.gate.gimbal_valid(Bool(data=False))
        self.gate.tick()
        self.assertFalse(self.gate.armed)

    def test_yaw_only_gimbal_joint_feedback_is_required(self):
        self.gate.destroy_node()
        self.gate = MotionGate(parameter_overrides=[
            Parameter('require_gimbal_state', value=True),
            Parameter('lidar_follows_pitch', value=False)])
        self.populate()
        self.gate.gimbal_valid(Bool(data=True))
        joints = JointState()
        joints.header.stamp = self.gate.get_clock().now().to_msg()
        joints.name = ['gimbal_yaw_joint']
        joints.position = [.2]
        self.gate.gimbal_joint(joints)
        self.assertEqual(self.gate.health(), '')
        self.arm()
        self.gate.tick()
        self.assertTrue(self.gate.armed)


class NavigationProfileTests(unittest.TestCase):
    def test_high_speed_profile_uses_mppi_and_smac_within_chassis_limits(self):
        config_dir = Path(__file__).resolve().parents[1] / 'config'
        standard = yaml.safe_load((config_dir / 'nav2.yaml').read_text(encoding='utf-8'))
        high_speed = yaml.safe_load((config_dir / 'nav2_high_speed.yaml').read_text(encoding='utf-8'))
        self.assertEqual(
            standard['controller_server']['ros__parameters']['FollowPath']['inner_plugin'],
            'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
        follow = high_speed['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(follow['plugin'], 'goal_approach_controller::GoalApproachController')
        self.assertEqual(follow['inner_plugin'], 'nav2_mppi_controller::MPPIController')
        self.assertEqual(follow['motion_model'], 'DiffDrive')
        self.assertLessEqual(follow['vx_max'], 0.30)
        self.assertEqual((follow['vy_max'], follow['vy_min']), (0.0, 0.0))
        self.assertLessEqual(follow['wz_max'], 0.50)
        self.assertEqual(
            high_speed['planner_server']['ros__parameters']['GridBased']['plugin'],
            'nav2_smac_planner/SmacPlanner2D')
        self.assertEqual(
            high_speed['bt_navigator']['ros__parameters']['robot_base_frame'],
            'base_footprint')
        self.assertEqual(
            high_speed['local_costmap']['local_costmap']['ros__parameters']['global_frame'],
            'camera_init')

    def test_launch_declares_profile_and_waypoint_bridge(self):
        launch = (Path(__file__).resolve().parents[1] / 'launch' /
                  'live_mapping.launch.py').read_text(encoding='utf-8')
        for text in ('nav_profile', 'max_linear_speed', 'max_angular_speed',
                     'waypoint_editor_bridge', 'waypoint_through_nav2',
                     'nav2_high_speed.yaml'):
            self.assertIn(text, launch)
        bridge = (Path(__file__).resolve().parents[2] / 'waypoint_editor' / 'src' /
                  'waypoint_through_nav2.cpp').read_text(encoding='utf-8')
        self.assertIn('live/waypoint_editor_active', bridge)
        self.assertIn('/navigate_through_poses', bridge)


if __name__ == '__main__':
    unittest.main(verbosity=2)
