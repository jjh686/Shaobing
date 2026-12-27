#!/usr/bin/env python3
"""Exercise the decision-to-Nav2 path with an unarmed Gazebo Fortress test base."""

import argparse
import json
import math
import os
import shutil
import struct
import subprocess
import tempfile
import time
import uuid
from contextlib import ExitStack
from copy import deepcopy
from pathlib import Path

import rclpy
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

from gazebo_world_fixture import write_world
from navigation_closed_loop import (
    DECISION, SOURCE, START, TARGET, Harness, executable, process, referee_frame, wait_until, write_tasks,
)

WORLD = 'offline_3v3'
MODEL = 'offline_base'
DRIVE = '/model/' + MODEL
WORLD_TOPICS = '/world/' + WORLD
DECISION_TF = DECISION + '/decision_tf'
ROUTE_NS = DECISION + '/route'
SCENARIO_PATROL = ('practice_patrol', 0.0, 0.0)
SCENARIO_PHASES = {'waiting': 3, 'running': 4}


class GazeboHarness(Harness):
    def __init__(self):
        super().__init__(mock_motion=False)
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.send_pose = False
        self.feed_decision_tf = True
        self.world_pose = None
        self.last_pose = 0.0
        self.joint_angles = [0.0, 0.0]
        self.joints = self.create_publisher(JointState, '/joint_states', 10)
        self.sensor_transforms = Buffer(node=self)
        self.tf_listener = TransformListener(self.sensor_transforms, self)
        self.decision_tf = self.create_publisher(TFMessage, DECISION_TF, 10)
        self.spin_pub = self.create_publisher(Twist, DRIVE + '/cmd_vel', 10)
        self._spinning_in_place = False
        self.scenario_referee = False
        self.heavy_hp = 450
        self.infantry_hp = 350
        self.ally_control = 600
        self.enemy_control = 600
        self.stage_remaining_s = 240
        self.heavy_pos = None
        self.infantry_pos = None
        self.central_owner = 0  # 0=neutral, 1=ally(red), 2=enemy(blue)
        self.heat = 0
        self.ammo = 750
        self.hurt = False
        self.hurt_seq = 0
        self.supply_rfid = False
        self.create_subscription(TFMessage, WORLD_TOPICS + '/pose/info', self.observe_world,
                                 qos_profile_sensor_data)

    def observe_world(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == MODEL:
                self.world_pose = transform.transform
                self.last_pose = time.monotonic()
                return

    @property
    def position(self):
        if self.world_pose is None:
            return None
        xyz = self.world_pose.translation
        return xyz.x, xyz.y

    def inputs(self):
        now = self.clock.now()
        if now.nanoseconds == 0:
            return
        if self.scenario_referee:
            self._publish_scenario_referee()
        else:
            super().inputs()
        joints = JointState(name=['gimbal_yaw_joint', 'gimbal_pitch_joint'], position=self.joint_angles)
        joints.header.stamp = now.to_msg()
        self.joints.publish(joints)
        if self.world_pose is None or time.monotonic() - self.last_pose > 0.25:
            return
        pose = TransformStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = 'map'
        pose.child_frame_id = 'base_footprint'
        pose.transform = self.world_pose
        self.tf.sendTransform(pose)
        if self.feed_decision_tf:
            self.decision_tf.publish(TFMessage(transforms=[pose]))
        nav_busy = bool(self.status) and self.status[-1].startswith(('sending:', 'active:'))
        want_spin = (
            bool(self.intents)
            and self.intents[-1].chassis_mode_request == 'spin'
            and self.intents[-1].mode not in ('LocalizationLost', 'WaitGame', 'WaitState', 'Dead', 'Disabled')
        )
        if want_spin and not nav_busy:
            spin_cmd = Twist()
            spin_cmd.angular.z = 3.5
            self.spin_pub.publish(spin_cmd)
            self._spinning_in_place = True
        elif self._spinning_in_place:
            self.spin_pub.publish(Twist())
            self._spinning_in_place = False

    def _publish_scenario_referee(self):
        from std_msgs.msg import UInt8MultiArray

        if not self.phase:
            return
        game = bytes([(self.phase << 4) | 4]) + struct.pack('<HQ', self.stage_remaining_s, 0)
        robot = bytearray(17)
        robot[0] = 7  # Red sentry
        struct.pack_into('<HHHHHfB', robot, 2, self.hp, self.max_hp, 30, 260, 100, 25.0, 7)

        hp_payload = bytearray(24)
        for off, val in ((0, self.heavy_hp), (4, self.infantry_hp), (10, self.hp),
                         (20, self.ally_control), (22, self.enemy_control)):
            struct.pack_into('<H', hp_payload, off, val)

        event_payload = struct.pack('<II', 0, (self.central_owner & 3) << 26)
        heat_payload = bytes(8) + struct.pack('<HHH', 60, self.heat, 0)
        ammo_payload = struct.pack('<HHHH', self.ammo, 0, 100, 0)
        rfid_payload = struct.pack('<IH', 1 if self.supply_rfid else 0, 0)

        pos_payload = bytearray(40)
        if self.heavy_pos is not None:
            struct.pack_into('<ff', pos_payload, 0, self.heavy_pos[0] + 6.0, 4.0 - self.heavy_pos[1])
        if self.infantry_pos is not None:
            struct.pack_into('<ff', pos_payload, 16, self.infantry_pos[0] + 6.0, 4.0 - self.infantry_pos[1])

        stream = (
            referee_frame(0x0001, game)
            + referee_frame(0x0201, bytes(robot))
            + referee_frame(0x0003, bytes(hp_payload))
            + referee_frame(0x0101, event_payload)
            + referee_frame(0x0202, heat_payload)
            + referee_frame(0x0208, ammo_payload)
            + referee_frame(0x0209, rfid_payload)
            + referee_frame(0x020B, bytes(pos_payload))
        )
        if self.hurt:
            self.hurt_seq = (self.hurt_seq + 1) & 0xFFFF
            hurt_payload = bytes([0x00]) + struct.pack('<Hhh', self.hurt_seq, 0, 0)
            stream += referee_frame(0x0206, hurt_payload)
        self.raw.publish(UInt8MultiArray(data=list(stream)))


def nav2_parameters(folder, interactive=False):
    share = Path(get_package_share_directory('nav2_bringup'))
    defaults = yaml.safe_load((share / 'params' / 'nav2_params.yaml').read_text())
    planner = defaults['planner_server']['ros__parameters']
    planner['GridBased'].update(allow_unknown=False, tolerance=0.0)
    for layer in ('global_costmap', 'local_costmap'):
        params = defaults[layer][layer]['ros__parameters']
        params.update(global_frame='map', robot_base_frame='base_footprint',
                      robot_radius=0.36, plugins=['static_layer', 'inflation_layer'])
        params['static_layer'].update(map_topic='/map', subscribe_to_updates=False)
        params['inflation_layer'].update(inflation_radius=0.65, cost_scaling_factor=3.0)
    control = defaults['controller_server']['ros__parameters']
    control['odom_topic'] = DRIVE + '/odometry'
    control['progress_checker'].update(required_movement_radius=0.08, movement_time_allowance=15.0)
    control['general_goal_checker'].update(xy_goal_tolerance=0.16, yaw_goal_tolerance=0.25)
    control['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': 1.20 if interactive else 0.23,
        'rotate_to_heading_angular_vel': 2.5 if interactive else 0.8,
    }
    navigator = defaults['bt_navigator']['ros__parameters']
    navigator.update(robot_base_frame='base_footprint', odom_topic=DRIVE + '/odometry')
    for name, planner_node, goal in (
        ('nav_to_pose', 'ComputePathToPose', 'goal'),
        ('nav_through_poses', 'ComputePathThroughPoses', 'goals'),
    ):
        tree_path = folder / (name + '.xml')
        tree_path.write_text(
            '<root main_tree_to_execute="Main"><BehaviorTree ID="Main"><Sequence>'
            f'<{planner_node} {goal}="{{{goal}}}" path="{{path}}" planner_id="GridBased"/>'
            '<FollowPath path="{path}" controller_id="FollowPath"/>'
            '</Sequence></BehaviorTree></root>', encoding='utf-8')
        navigator[f'default_{name}_bt_xml'] = str(tree_path)
    params_path = folder / 'nav2.yaml'
    params_path.write_text(yaml.safe_dump({
        '/**': {'ros__parameters': {'use_sim_time': True}},
        **{name: defaults[name] for name in
           ('bt_navigator', 'controller_server', 'local_costmap', 'planner_server', 'global_costmap')},
        ROUTE_NS.lstrip('/'): {name: deepcopy(defaults[name])
                              for name in ('planner_server', 'global_costmap')},
    }), encoding='utf-8')
    return params_path


def exercise(executor, harness, children):
    def wait(condition, description, timeout=18):
        wait_until(executor, condition, description, children, timeout=timeout)

    wait(harness.routes_verified, 'Gazebo pose and independently verified routes', 45)
    assert math.dist(harness.position, START) < 0.08, harness.position
    buffer = harness.sensor_transforms
    camera = 'front_camera_optical'
    lidar = 'front_mid360'
    wait(lambda: buffer.can_transform('map', camera, Time()) and buffer.can_transform('map', lidar, Time()),
         'camera and lidar connected to the Gazebo map pose')
    initial = buffer.lookup_transform('base_footprint', camera, Time()).transform.rotation
    initial_lidar = buffer.lookup_transform('base_footprint', lidar, Time()).transform
    harness.joint_angles = [0.25, -0.15]

    def camera_rotated():
        current = buffer.lookup_transform('base_footprint', camera, Time()).transform.rotation
        dot = initial.x * current.x + initial.y * current.y + initial.z * current.z + initial.w * current.w
        return 2.0 * math.acos(min(1.0, abs(dot))) > 0.20

    wait(camera_rotated, 'camera TF following the simulated yaw and pitch')
    assert buffer.lookup_transform('base_footprint', lidar, Time()).transform == initial_lidar
    print('PASS: camera and lidar share the Gazebo map TF. Joint changes move the camera TF only.')
    harness.phase = 3
    wait(lambda: any(msg.mode == 'WaitGame' for msg in harness.intents), 'waiting decision')
    harness.phase = 4
    wait(lambda: 'active:red_supply' in harness.status, 'Nav2 accepting the decision goal')
    origin = harness.position
    wait(lambda: math.dist(harness.position, origin) >= 0.12, 'physical Gazebo motion', 24)
    traveled = math.dist(harness.position, origin)

    harness.feed_decision_tf = False
    wait(lambda: any(msg.mode == 'LocalizationLost' for msg in harness.intents)
         and 'canceled:red_supply' in harness.status, 'Nav2 canceling after decision TF becomes stale')
    stop_pose = harness.position
    assert math.dist(stop_pose, TARGET) > 0.18, stop_pose
    deadline = time.monotonic() + 1.0

    def stationary_window():
        assert time.monotonic() - harness.last_pose < 0.35, 'Gazebo pose stream stopped during stop check'
        assert math.dist(harness.position, stop_pose) < 0.08, 'Gazebo kept moving after cancellation'
        return time.monotonic() >= deadline

    wait(stationary_window, 'stationary physical pose after cancellation', 2)
    stop_drift = math.dist(harness.position, stop_pose)

    harness.feed_decision_tf = True
    wait(lambda: 'succeeded:red_supply' in harness.status, 'Nav2 reaching the target after TF recovery', 32)
    goal_error = math.dist(harness.position, TARGET)
    assert goal_error < 0.19, (harness.position, goal_error)
    assert harness.verified_targets == {'red_supply', 'start_marker'}, harness.verified_targets
    print(f'PASS: Gazebo translated {traveled:.3f} m; after cancel, drift was {stop_drift:.3f} m; '
          f'after restoring TF, Nav2 succeeded with {goal_error:.3f} m world-pose error.')


def gazebo_gui_command(world):
    gui_config = SOURCE / 'config' / 'gazebo_3v3.config'
    command = ['ign', 'gazebo', '-r', str(world), '--gui-config', str(gui_config),
               '--render-engine', 'ogre2', '--render-engine-gui', 'ogre2']
    if os.environ.get('WSL_DISTRO_NAME') and os.environ.get('WAYLAND_DISPLAY'):
        return ['env', 'MESA_EXTENSION_OVERRIDE=+GL_ARB_copy_image', *command]
    return command


def ensure_wslg_ready():
    fix_script = Path.home() / 'wslg-fix.sh'
    if fix_script.exists():
        subprocess.run(['bash', str(fix_script)], check=False)


def sanitize_gui_env():
    if os.environ.get('GALLIUM_DRIVER') == 'd3d12':
        os.environ.pop('GALLIUM_DRIVER', None)
    if os.path.exists('/usr/lib/wsl/lib/libd3d12.so'):
        ext = os.environ.get('MESA_EXTENSION_OVERRIDE', '')
        if '+GL_ARB_copy_image' not in ext:
            os.environ['MESA_EXTENSION_OVERRIDE'] = (ext + ' +GL_ARB_copy_image').strip()


def read_scenario(path):
    scenario = yaml.safe_load(path.read_text(encoding='utf-8'))
    required = {'phase', 'hp', 'max_hp', 'localization'}
    optional = {
        'patrol', 'heavy_hp', 'infantry_hp', 'ally_control', 'enemy_control', 'stage_remaining_s',
        'heavy_pos', 'infantry_pos', 'central_owner', 'heat', 'ammo', 'hurt', 'supply_rfid',
    }
    if not isinstance(scenario, dict) or not required <= scenario.keys() or set(scenario) - required - optional:
        raise ValueError('Unknown or missing keys in scenario file.')
    phase = scenario['phase']
    hp, max_hp = scenario['hp'], scenario['max_hp']
    if not isinstance(phase, str) or phase not in SCENARIO_PHASES:
        raise ValueError('phase must be waiting or running.')
    if type(hp) is not int or type(max_hp) is not int or not 0 <= hp <= max_hp <= 65535 or not max_hp:
        raise ValueError('Expected integer HP with 0 <= hp <= max_hp and 1 <= max_hp <= 65535.')
    if type(scenario['localization']) is not bool:
        raise ValueError('localization must be true or false.')
    for key, hi in (('heavy_hp', 65535), ('infantry_hp', 65535), ('ally_control', 65535),
                    ('enemy_control', 65535), ('stage_remaining_s', 65535),
                    ('heat', 1000), ('ammo', 65535)):
        if key in scenario and (type(scenario[key]) is not int or not 0 <= scenario[key] <= hi):
            raise ValueError(f'{key} must be an integer in [0, {hi}].')
    for key in ('hurt', 'supply_rfid'):
        if key in scenario and type(scenario[key]) is not bool:
            raise ValueError(f'{key} must be true or false.')
    owner = scenario.get('central_owner', 'neutral')
    if owner not in ('neutral', 'ally', 'enemy'):
        raise ValueError('central_owner must be neutral, ally, or enemy.')
    for key in ('patrol', 'heavy_pos', 'infantry_pos'):
        pt = scenario.get(key)
        if pt is not None:
            if (not isinstance(pt, list) or len(pt) != 2
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in pt)):
                raise ValueError(f'{key} must be [x, y] with two finite numbers.')
            scenario[key] = [float(pt[0]), float(pt[1])]
    return scenario


def follow_scenario(executor, harness, children, gui, path, telemetry_out=None):
    harness.scenario_referee = True
    harness.phase = SCENARIO_PHASES['waiting']
    wait_until(executor, lambda: any(msg.mode == 'WaitGame' for msg in harness.intents),
               'decision receiving the initial waiting state', children, timeout=30)
    wait_until(executor, lambda: {'red_supply', 'central_zone', SCENARIO_PATROL[0]} <= harness.verified_targets,
               'verification of manual scenario routes', children, timeout=45)
    print(f'Manual scenario ready. Edit and save {path}. Close Gazebo or press Ctrl+C to stop.', flush=True)
    previous = error = intent = status = None
    previous_patrol = None
    next_read = 0.0
    t_start = time.monotonic()
    telemetry_file = None
    if telemetry_out is not None:
        telemetry_out.parent.mkdir(parents=True, exist_ok=True)
        telemetry_file = telemetry_out.open('w', encoding='utf-8')
    owner_map = {'neutral': 0, 'ally': 1, 'enemy': 2}
    try:
        while rclpy.ok() and (gui is None or gui.poll() is None):
            executor.spin_once(timeout_sec=0.1)
            if any(child.poll() is not None for child in children if child is not gui):
                ended = [(i, c.returncode) for i, c in enumerate(children) if c is not gui and c.poll() is not None]
                raise RuntimeError(f'A scenario process exited: {ended}')
            now = time.monotonic()
            if now >= next_read:
                next_read = now + 0.25
                try:
                    scenario = read_scenario(path)
                except (OSError, ValueError, yaml.YAMLError) as exc:
                    if str(exc) != error:
                        error = str(exc)
                        print(f'Scenario input ignored: {error}', flush=True)
                else:
                    live = {key: value for key, value in scenario.items() if key != 'patrol'}
                    patrol = scenario.get('patrol', list(SCENARIO_PATROL[1:]))
                    if live != previous:
                        harness.hp, harness.max_hp = live['hp'], live['max_hp']
                        harness.phase = SCENARIO_PHASES[live['phase']]
                        harness.feed_decision_tf = live['localization']
                        harness.heavy_hp = live.get('heavy_hp', 450)
                        harness.infantry_hp = live.get('infantry_hp', 350)
                        harness.ally_control = live.get('ally_control', 600)
                        harness.enemy_control = live.get('enemy_control', 600)
                        harness.stage_remaining_s = live.get('stage_remaining_s', 240)
                        harness.heavy_pos = live.get('heavy_pos')
                        harness.infantry_pos = live.get('infantry_pos')
                        harness.central_owner = owner_map[live.get('central_owner', 'neutral')]
                        harness.heat = live.get('heat', 0)
                        harness.ammo = live.get('ammo', 750)
                        harness.hurt = live.get('hurt', False)
                        harness.supply_rfid = live.get('supply_rfid', False)
                        previous = live
                        print(f'Scenario: {live}', flush=True)
                    if previous_patrol is not None and patrol != previous_patrol:
                        print('Patrol point changed; restart the scenario to apply it.', flush=True)
                    previous_patrol = patrol
                    error = None
                if telemetry_file is not None:
                    pos = harness.position
                    latest_intent = harness.intents[-1] if harness.intents else None
                    rec = {
                        't': round(now - t_start, 3),
                        'x': round(pos[0], 4) if pos else None,
                        'y': round(pos[1], 4) if pos else None,
                        'mode': latest_intent.mode if latest_intent else '',
                        'target': (latest_intent.target or '') if latest_intent else '',
                        'reason': latest_intent.reason if latest_intent else '',
                        'chassis': (latest_intent.chassis_mode_request or 'normal') if latest_intent else '',
                        'vision': (latest_intent.vision_mode_request or 'idle') if latest_intent else '',
                        'fire': bool(latest_intent.fire_allowed) if latest_intent else False,
                        'team': (latest_intent.team_situation or '') if latest_intent else '',
                        'nav_status': harness.status[-1] if harness.status else '',
                        'phase': harness.phase,
                        'hp': harness.hp,
                        'max_hp': harness.max_hp,
                        'heat': harness.heat,
                        'localization': harness.feed_decision_tf,
                        'hurt': harness.hurt,
                        'remaining_s': harness.stage_remaining_s,
                    }
                    telemetry_file.write(json.dumps(rec, ensure_ascii=False) + '\n')
                    telemetry_file.flush()
            if harness.intents:
                msg = harness.intents[-1]
                result = (
                    msg.mode, msg.target or '-', msg.reason,
                    msg.chassis_mode_request or 'normal', msg.vision_mode_request or 'idle',
                    bool(msg.fire_allowed), msg.team_situation or '-',
                )
                if result != intent:
                    intent = result
                    print(
                        f'Decision: {intent[0]}  target={intent[1]}  reason={intent[2]}  '
                        f'chassis={intent[3]}  vision={intent[4]}  fire={int(intent[5])}  team={intent[6]}',
                        flush=True,
                    )
            if harness.status and harness.status[-1] != status:
                status = harness.status[-1]
                print(f'Navigation: {status}', flush=True)
    finally:
        if telemetry_file is not None:
            telemetry_file.close()


def run(executor, harness, folder, cleanup, show_gui, scenario, show_rviz=False, telemetry_out=None):
    children = []

    def start(label, command):
        child = cleanup.enter_context(process(command, folder / (label + '.log')))
        children.append(child)
        return child

    def node(package, program, *args, label=None):
        start(label or program, [executable(package, program), '--ros-args', *args])

    map_path = SOURCE / 'maps' / 'offline' / 'red_map.yaml'
    world = folder / 'offline_3v3.sdf'
    write_world(map_path, world, START)
    tasks = folder / 'tasks.yaml'
    if scenario is None:
        write_tasks(tasks)
    else:
        patrol = read_scenario(scenario).get('patrol', SCENARIO_PATROL[1:])
        tasks.write_text(yaml.safe_dump({'map_frame': 'map', 'objectives': [
            {'id': 'red_supply', 'kind': 'recovery', 'x': TARGET[0], 'y': TARGET[1], 'risk': 0.1},
            {'id': 'central_zone', 'kind': 'zone', 'x': 0.0, 'y': 0.0, 'risk': 0.2},
            {'id': 'red_cover', 'kind': 'defence', 'x': -1.8, 'y': 1.5, 'risk': 0.2},
            {'id': SCENARIO_PATROL[0], 'kind': 'patrol', 'x': patrol[0], 'y': patrol[1], 'risk': 0.1},
        ]}), encoding='utf-8')
    robot = SOURCE / 'robot_description' / 'sentry_preview.urdf.xacro'
    model_params = folder / 'preview_model.yaml'
    model_params.write_text(yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {
        'robot_description': xacro.process_file(str(robot)).toxml(),
    }}}), encoding='utf-8')
    params = ('--params-file', str(nav2_parameters(folder, interactive=scenario is not None)))
    sim = ('-p', 'use_sim_time:=true')
    ns = ('-r', '__ns:=' + DECISION)
    if show_gui:
        gui = start('gazebo', gazebo_gui_command(world))
    else:
        start('gazebo', ['ign', 'gazebo', '-s', '-r', str(world)])
        gui = None
    if show_rviz:
        rviz_cfg = SOURCE / 'config' / 'decision_gazebo.rviz'
        start('rviz2', [executable('rviz2', 'rviz2'), '-d', str(rviz_cfg), '--ros-args', *sim])
    start('gz_bridge', [executable('ros_gz_bridge', 'parameter_bridge'),
                        DRIVE + '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                        DRIVE + '/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                        WORLD_TOPICS + '/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                        WORLD_TOPICS + '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                        '--ros-args', '-r', WORLD_TOPICS + '/clock:=/clock'])
    node('robot_state_publisher', 'robot_state_publisher', *sim, '--params-file', str(model_params))
    node('nav2_map_server', 'map_server', *sim, '-p', f'yaml_filename:={map_path}')
    node('nav2_planner', 'planner_server', *params)
    node('nav2_planner', 'planner_server', *params, '-r', '__ns:=' + ROUTE_NS, label='route_planner')
    node('nav2_controller', 'controller_server', *params, '-r', 'cmd_vel:=' + DRIVE + '/cmd_vel')
    node('nav2_bt_navigator', 'bt_navigator', *params)
    node('nav2_lifecycle_manager', 'lifecycle_manager', *sim, '-p', 'autostart:=true',
         '-p', 'node_names:=[map_server,planner_server,controller_server,bt_navigator]')
    node('nav2_lifecycle_manager', 'lifecycle_manager', *sim,
         '-r', '__ns:=' + ROUTE_NS, '-p', 'autostart:=true',
         '-p', 'node_names:=[planner_server]', label='route_lifecycle')
    node('rm2027_decision', 'navigation_evidence.py', *ns, *sim,
         '-p', f'tasks_file:={tasks}', '-p', 'protected_map_confirmed:=true',
         '-p', f'planner_action:={ROUTE_NS}/compute_path_to_pose', '-r', '/tf:=' + DECISION_TF)
    node('rm2027_decision', 'referee_state_adapter.py', *ns, *sim, '-p', 'vision_status:=false')
    node('rm2027_decision', 'rm2027_tree', *ns,
         '--params-file', str(SOURCE / 'config' / 'decision.yaml'),
         *sim, '-p', 'enabled:=true',
         '-p', f'tree_file:={SOURCE / "behavior_trees" / "intents.xml"}')
    node('rm2027_decision', 'intent_nav_bridge.py', *ns, *sim,
         '-p', 'execute_navigation:=true', '-p', f'tasks_file:={tasks}',
         '-p', 'navigation_action:=/navigate_to_pose')
    try:
        if scenario is not None:
            follow_scenario(executor, harness, children, gui, scenario, telemetry_out=telemetry_out)
            return
        exercise(executor, harness, children)
        if gui is not None:
            print('Gazebo is ready for inspection. Close the window or press Ctrl+C to stop.', flush=True)
            while rclpy.ok() and gui.poll() is None:
                executor.spin_once(timeout_sec=0.2)
    except (ExternalShutdownException, KeyboardInterrupt):
        if gui is None:
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gui', action='store_true', help='show Gazebo and keep the window open after the test')
    parser.add_argument('--rviz', action='store_true', help='also launch RViz2 showing map, costmaps, plan, and robot')
    parser.add_argument('--scenario', type=Path, help='open Gazebo with a live-editable scenario YAML file')
    parser.add_argument('--telemetry-out', type=Path, help='write 4 Hz JSONL telemetry during scenario runs')
    args = parser.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not os.environ.get('ROS_DOMAIN_ID'):
        raise SystemExit('Set ROS_LOCALHOST_ONLY=1 and an unused ROS_DOMAIN_ID.')
    if not shutil.which('ign'):
        raise SystemExit('Gazebo Fortress (ign gazebo) is required.')
    if args.scenario is not None:
        try:
            read_scenario(args.scenario)
        except (OSError, ValueError, yaml.YAMLError) as exc:
            parser.error(str(exc))
    if args.gui or args.rviz:
        ensure_wslg_ready()
        sanitize_gui_env()
    os.environ['IGN_PARTITION'] = 'rm_offline_' + uuid.uuid4().hex
    rclpy.init()
    harness = GazeboHarness()
    executor = SingleThreadedExecutor()
    executor.add_node(harness)
    try:
        with tempfile.TemporaryDirectory(prefix='rm-gazebo-check-') as scratch, ExitStack() as cleanup:
            run(executor, harness, Path(scratch), cleanup, args.gui, args.scenario,
                show_rviz=args.rviz, telemetry_out=args.telemetry_out)
    finally:
        executor.shutdown()
        harness.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
