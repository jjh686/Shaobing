"""New live SLAM map -> Nav2 -> bounded exploration, fixed or gimbal-rotating lidar."""
import ipaddress
import json
import math
import subprocess
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rm_live_nav.geometry import validate_mounting


def setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    nav = value('navigation').lower() == 'true'
    nav_profile = value('nav_profile')
    if nav_profile not in ('standard', 'high_speed'):
        raise RuntimeError('nav_profile must be standard or high_speed')
    profile_defaults = {'standard': (0.1, 0.25), 'high_speed': (0.30, 0.50)}
    default_linear, default_angular = profile_defaults[nav_profile]
    max_linear_text = value('max_linear_speed')
    max_angular_text = value('max_angular_speed')
    max_linear = default_linear if max_linear_text == '' else float(max_linear_text)
    max_angular = default_angular if max_angular_text == '' else float(max_angular_text)
    if not math.isfinite(max_linear) or max_linear <= 0.0 or not math.isfinite(max_angular) or max_angular <= 0.0:
        raise RuntimeError('max_linear_speed and max_angular_speed must be finite and positive')
    goal_owner = value('goal_owner')
    keepout_map = value('keepout_map')
    static_map = value('static_map')
    prior_pcd = value('prior_pcd')
    if keepout_map and (not nav or not Path(keepout_map).is_file()):
        raise RuntimeError('keepout_map requires navigation and a readable Nav2 mask YAML')
    if static_map and not Path(static_map).is_file():
        raise RuntimeError(f'static_map not readable: {static_map}')
    if prior_pcd and not Path(prior_pcd).is_file():
        raise RuntimeError(f'prior_pcd not readable: {prior_pcd}')
    root, runtime = Path(value('source_root')), Path(value('runtime'))
    mounting = None
    if nav:
        with open(value('mounting_config')) as stream:
            mounting = validate_mounting(yaml.safe_load(stream))
        footprint = mounting.footprint
    with open(root/'local/chassis_nav2_params.yaml') as stream:
        params = yaml.safe_load(stream)
    lio = params['point_lio']['ros__parameters']
    lio['publish'].update(tf_send_en=False, path_en=True)
    lio['pcd_save']['pcd_save_en'] = False
    # IMU initialization aligns the observed tilted gravity with the world -Z.
    lio['mapping'].update(gravity=[0., 0., -9.81], gravity_init=[0., 0., -9.81])
    lio['common'].update(lid_topic='livox/lidar', imu_topic='livox/imu')
    slam = params['slam_toolbox']['ros__parameters']
    base = 'base_footprint' if nav else 'mapping_base'
    slam.update(odom_frame='camera_init', base_frame=base, scan_topic='/live/scan',
                transform_publish_period=0.0, use_scan_matching=False, do_loop_closing=False,
                min_laser_range=0.1, minimum_travel_distance=0.0,
                minimum_travel_heading=0.0, minimum_time_interval=0.2)
    nodes = []
    if value('start_lidar').lower() == 'true':
        host, lidar = str(ipaddress.IPv4Address(value('host_ip'))), str(ipaddress.IPv4Address(value('lidar_ip')))
        interfaces = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr', 'show'], text=True))
        assigned = [address['local'] for interface in interfaces for address in interface.get('addr_info', [])]
        if host not in assigned:
            raise RuntimeError(f'Radar host IP {host} is not assigned to a local interface. Check ip -br -4 addr and the radar Ethernet adapter; no network settings were changed.')
        with open(root/'外部依赖源码/livox_ros_driver2/config/MID360_config.json') as stream:
            driver = json.load(stream)
        for key in ('cmd_data_ip', 'push_msg_ip', 'point_data_ip', 'imu_data_ip'):
            driver['Mid360s']['host_net_info'][key] = host
        driver['lidar_configs'][0]['ip'] = lidar
        runtime.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile('w', prefix='live-mid360-', suffix='.json', dir=runtime, delete=False) as config:
            json.dump(driver, config)
        nodes.append(Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_ros_driver2', output='screen', parameters=[{
                'xfer_format': 4, 'multi_topic': 0, 'data_src': 0,
                'publish_freq': 20., 'frame_id': 'front_mid360', 'user_config_path': config.name}]))
    nodes += [
        Node(package='point_lio', executable='pointlio_mapping', name='point_lio', output='screen', parameters=[lio]),
        Node(package='rm_live_nav', executable='lio_frames', output='screen', parameters=[{
            'mapping_only': not nav, 'mounting_config': value('mounting_config'),
            'imu_lidar_t': lio['mapping']['extrinsic_T'], 'imu_lidar_r': lio['mapping']['extrinsic_R']}]),
        (Node(package='small_gicp_relocalization',
              executable='small_gicp_relocalization_node',
              name='small_gicp_relocalization', output='screen',
              parameters=[{
                  'use_sim_time': False,
                  'num_threads': 4,
                  'num_neighbors': 20,
                  'global_leaf_size': 0.20,
                  'registered_leaf_size': 0.15,
                  'max_dist_sq': 10.0,
                  'map_frame': 'map',
                  'odom_frame': 'camera_init',
                  'base_frame': 'base_footprint',
                  'robot_base_frame': 'base_footprint',
                  'lidar_frame': 'base_footprint',
                  'prior_pcd_file': str(Path(prior_pcd).resolve()),
                  'input_cloud_topic': '/live/cloud',
                  'init_pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
              }])
         if prior_pcd else
         Node(package='tf2_ros', executable='static_transform_publisher', name='live_map_origin',
              arguments=['--frame-id', 'map', '--child-frame-id', 'camera_init'])),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='live_scan', output='screen', parameters=[{
                 'target_frame': base, 'transform_tolerance': 0.1,
                 'min_height': 0.14 if nav else -0.30, 'max_height': 1.5,
                 'min_intensity': 0., 'max_intensity': 255., 'angle_min': -math.pi,
                 'angle_max': math.pi, 'angle_increment': math.pi/360.,
                 'scan_time': .05, 'range_min': .1, 'range_max': 10., 'use_inf': True}],
             remappings=[('cloud_in', 'live/cloud'), ('scan', 'live/scan')]),
        *([] if static_map else [
            Node(package='slam_toolbox', executable='sync_slam_toolbox_node', name='slam_toolbox',
                 output='screen', parameters=[slam]),
            Node(executable='/usr/bin/python3', name='live_map_recorder', output='screen',
                 arguments=[str(root/'scripts/mid360_map_recorder.py')],
                 parameters=[{'output_dir': value('output_dir')}],
                 remappings=[('cloud_registered', 'live/cloud')]),
        ]),
    ]
    if nav:
        share = Path(get_package_share_directory('rm_live_nav'))
        nav_config = 'nav2_high_speed.yaml' if nav_profile == 'high_speed' else 'nav2.yaml'
        with open(share/'config'/nav_config) as stream:
            nav_params = yaml.safe_load(stream)
        lifecycle = []
        if static_map:
            nodes.append(
                Node(package='nav2_map_server', executable='map_server', name='map_server',
                     parameters=[{'yaml_filename': str(Path(static_map).resolve()),
                                  'frame_id': 'map'}], output='screen'))
            lifecycle.append('map_server')
        if keepout_map:
            mask_topic = '/live/keepout_mask'
            info_topic = '/live/keepout_info'
            nodes += [
                Node(package='nav2_map_server', executable='map_server', name='live_keepout_map',
                     parameters=[{'yaml_filename': str(Path(keepout_map).resolve()),
                                  'frame_id': 'map', 'topic_name': mask_topic}], output='screen'),
                Node(package='nav2_map_server', executable='costmap_filter_info_server',
                     name='live_keepout_info', parameters=[{
                         'type': 0, 'filter_info_topic': info_topic, 'mask_topic': mask_topic,
                         'base': 0.0, 'multiplier': 1.0}], output='screen'),
            ]
            lifecycle += ['live_keepout_map', 'live_keepout_info']
        for name in ('local_costmap', 'global_costmap'):
            costmap = nav_params[name][name]['ros__parameters']
            costmap['footprint'] = json.dumps(footprint.tolist())
            if keepout_map:
                costmap.setdefault('filters', []).append('keepout_filter')
                costmap['keepout_filter'] = {
                    'plugin': 'nav2_costmap_2d::KeepoutFilter', 'filter_info_topic': info_topic,
                }
        nav_params['bt_navigator']['ros__parameters'].update(
            default_nav_to_pose_bt_xml=str(share/'config/navigate.xml'),
            default_nav_through_poses_bt_xml=str(share/'config/navigate_through.xml'))
        # File parameters keep the nested costmap node selectors intact.
        with tempfile.NamedTemporaryFile('w', prefix='live-nav2-', suffix='.yaml', dir=runtime, delete=False) as output:
            yaml.safe_dump(nav_params, output)
        if keepout_map and goal_owner == 'decision':
            # Goal previews use a different Action server from Nav2's running behavior tree.
            probe_params = {name: nav_params[name] for name in ('planner_server', 'global_costmap')}
            with tempfile.NamedTemporaryFile('w', prefix='live-decision-planner-', suffix='.yaml',
                                             dir=runtime, delete=False) as probe_file:
                yaml.safe_dump({'decision_route': probe_params}, probe_file)
            nodes += [
                Node(package='nav2_planner', executable='planner_server', name='planner_server',
                     namespace='decision_route', output='screen', parameters=[probe_file.name]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager', namespace='decision_route',
                     parameters=[{'autostart': True, 'node_names': ['planner_server']}]),
            ]
        for package, executable in [('nav2_controller', 'controller_server'),
                                    ('nav2_planner', 'planner_server'), ('nav2_bt_navigator', 'bt_navigator')]:
            lifecycle.append(executable)
            nodes.append(Node(package=package, executable=executable, name=executable,
                output='screen', parameters=[output.name], remappings=[('cmd_vel', 'live/cmd_vel_raw')]))
        radius = float(max(math.hypot(*point) for point in footprint))+.15
        dynamic_gimbal = not mounting.fixed
        waypoint_file = value('waypoint_file') or str(runtime/'waypoints.csv')
        nodes += [
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='live_lifecycle', parameters=[{'autostart': True, 'node_names': lifecycle}]),
            Node(package='rm_chassis_comm', executable='chassis_node', name='chassis_comm', output='screen',
                 parameters=[{'connect': value('connect').lower() == 'true', 'enabled': False,
                              'route': 2, 'serial_port': value('serial_port'), 'send_hz': 50,
                              'command_timeout_ms': 250, 'feedback_timeout_ms': 400,
                              'max_linear_speed': max_linear, 'max_angular_speed': max_angular,
                              'frame_id': 'base_footprint', 'use_stamped_commands': True,
                              'require_frame_ready': True,
                              'require_gimbal_state': dynamic_gimbal,
                              'require_pitch_joint': dynamic_gimbal and mounting.lidar_follows_pitch,
                              'gimbal_state_timeout_ms': 400,
                              'sp_proxy_enabled': value('sp_proxy_enabled').lower() == 'true'}],
                 remappings=[('cmd_vel_stamped', 'live/cmd_vel'), ('cmd_vel', 'unused_cmd_vel')]),
            Node(package='rm_live_nav', executable='motion_gate', output='screen',
                 parameters=[{'stop_radius': 0.0, 'max_travel_radius': 0.0, 'static_map': bool(static_map), 'goal_owner': goal_owner,
                              'max_linear_speed': max_linear, 'max_angular_speed': max_angular,
                              'require_gimbal_state': dynamic_gimbal,
                              'lidar_follows_pitch': mounting.lidar_follows_pitch},
                             *([] if mounting.fixed else [{
                                 'yaw_joint': mounting.yaw_joint,
                                 **({'pitch_joint': mounting.pitch_joint}
                                    if mounting.lidar_follows_pitch else {})}])]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='live_base_link_alias',
                 arguments=['--x', '0', '--y', '0', '--z', '0',
                            '--roll', '0', '--pitch', '0', '--yaw', '0',
                            '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
            Node(package='rm_live_nav', executable='waypoint_manager', output='screen',
                 parameters=[{'waypoint_file': waypoint_file, 'frame_id': 'map',
                              'base_frame': 'base_footprint'}]),
        ]
        if value('waypoint_editor_bridge').lower() == 'true':
            nodes.append(Node(package='waypoint_editor', executable='waypoint_through_nav2',
                 name='waypoint_through_nav2', output='screen',
                 parameters=[{'waypoint_file': waypoint_file, 'frame_id': 'map'}]))
        if dynamic_gimbal:
            lidar_parent = 'gimbal_pitch' if mounting.lidar_follows_pitch else 'gimbal_yaw'
            nodes += [
                Node(package='rm_live_nav', executable='gimbal_tf_bridge', output='screen',
                     parameters=[{'mounting_config': value('mounting_config')}]),
                Node(package='tf2_ros', executable='static_transform_publisher',
                     name=('live_lidar_on_pitch' if mounting.lidar_follows_pitch
                           else 'live_lidar_on_yaw'),
                     arguments=['--x', str(mounting.lidar_translation[0]),
                                '--y', str(mounting.lidar_translation[1]),
                                '--z', str(mounting.lidar_translation[2]),
                                '--roll', str(mounting.lidar_rpy[0]),
                                '--pitch', str(mounting.lidar_rpy[1]),
                                '--yaw', str(mounting.lidar_rpy[2]),
                                '--frame-id', lidar_parent, '--child-frame-id', 'front_mid360']),
            ]
        else:
            nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                 name='live_lidar_mount',
                 arguments=['--x', str(mounting.translation[0]),
                            '--y', str(mounting.translation[1]),
                            '--z', str(mounting.translation[2]),
                            '--roll', str(mounting.rotation_rpy[0]),
                            '--pitch', str(mounting.rotation_rpy[1]),
                            '--yaw', str(mounting.rotation_rpy[2]),
                            '--frame-id', 'base_footprint', '--child-frame-id', 'front_mid360']))
        if goal_owner == 'exploration':
            nodes.append(Node(package='rm_live_nav', executable='frontier_explorer', output='screen',
                              parameters=[{'clearance': radius}]))
    if value('rviz').lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(
            Path(get_package_share_directory('rm_live_nav'))/'config/live.rviz')]))
    return nodes


def generate_launch_description():
    defaults = {'navigation': 'false', 'connect': 'false', 'start_lidar': 'true',
                'serial_port': '/dev/unused', 'host_ip': '192.168.1.50', 'lidar_ip': '192.168.1.106',
                'rviz': 'false', 'keepout_map': '', 'static_map': '', 'prior_pcd': '', 'waypoint_file': '',
                'max_linear_speed': '', 'max_angular_speed': '', 'waypoint_editor_bridge': 'true',
                'sp_proxy_enabled': 'false'}
    return LaunchDescription([DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()]+[
        DeclareLaunchArgument(key) for key in ('source_root', 'runtime', 'mounting_config', 'output_dir')]+[
        DeclareLaunchArgument('goal_owner', default_value='exploration', choices=['exploration', 'decision']),
        DeclareLaunchArgument('nav_profile', default_value='standard', choices=['standard', 'high_speed']),
        OpaqueFunction(function=setup)])
