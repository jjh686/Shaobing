"""PolarBear native 3D Nav2 + dynamic gimbal compensation (no motion_gate)."""
import json
import os
import tempfile
from pathlib import Path
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rm_live_nav.geometry import validate_mounting


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    runtime = Path(os.environ.get('RM_NAV_RUNTIME', str(Path.home() / '.cache/rm_sentry_nav'))).expanduser()
    map_dir = root / 'local/maps/20261229_192928'
    mounting_path = root / 'local/live_mounting.yaml'
    nav2_params = str(root / 'local/pb_real_nav2.yaml')
    # One goal per Nav2 action. Keep replanning, but never run the default
    # recovery tree's blind BackUp when an obstacle blocks the controller.
    navigate_bt = str(root / 'src/rm_live_nav/config/navigate.xml')
    serial_port = '/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_315D324A3034-if00'

    with open(mounting_path) as f:
        mounting = validate_mounting(yaml.safe_load(f))

    with open(root / 'local/chassis_nav2_params.yaml') as f:
        base_params = yaml.safe_load(f)
    lio = base_params['point_lio']['ros__parameters']
    lio['point_filter_num'] = 3
    lio['publish'].update(tf_send_en=False, path_en=True)
    lio['pcd_save']['pcd_save_en'] = False
    lio['mapping'].update(gravity=[0., 0., -9.81], gravity_init=[0., 0., -9.81])
    lio['common'].update(lid_topic='livox/lidar', imu_topic='livox/imu')

    livox_cfg = {
        'lidar_summary_info': {'lidar_type': 8},
        'Mid360s': {
            'lidar_net_info': {
                'cmd_data_port': 56100,
                'push_msg_port': 56200,
                'point_data_port': 56300,
                'imu_data_port': 56400,
                'log_data_port': 56500,
            },
            'host_net_info': {
                'cmd_data_ip': '192.168.1.50', 'cmd_data_port': 56101,
                'push_msg_ip': '192.168.1.50', 'push_msg_port': 56201,
                'point_data_ip': '192.168.1.50', 'point_data_port': 56301,
                'imu_data_ip': '192.168.1.50', 'imu_data_port': 56401,
                'log_data_ip': '', 'log_data_port': 56501,
            },
        },
        'lidar_configs': [{
            'ip': '192.168.1.106',
            'pcl_data_type': 1,
            'pattern_mode': 0,
            'extrinsic_parameter': {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0, 'x': 0, 'y': 0, 'z': 0},
        }],
    }
    runtime.mkdir(parents=True, exist_ok=True)
    cfg_file = tempfile.NamedTemporaryFile('w', prefix='pb-mid360-', suffix='.json', dir=runtime, delete=False)
    json.dump(livox_cfg, cfg_file)
    cfg_file.close()

    return LaunchDescription([
        DeclareLaunchArgument(
            'gimbal_scan_enabled',
            default_value='false',
            description='Enable path-triggered right-side gimbal scan control.'),
        Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='livox_ros_driver2',
            output='screen',
            parameters=[{
                'xfer_format': 4, 'multi_topic': 0, 'data_src': 0,
                'publish_freq': 20.0, 'frame_id': 'front_mid360',
                'user_config_path': cfg_file.name,
            }],
        ),
        Node(
            package='point_lio',
            executable='pointlio_mapping',
            name='point_lio',
            output='screen',
            parameters=[lio],
        ),
        Node(
            package='rm_live_nav',
            executable='lio_frames',
            output='screen',
            parameters=[{
                'mapping_only': False,
                'mounting_config': str(mounting_path),
                'imu_lidar_t': lio['mapping']['extrinsic_T'],
                'imu_lidar_r': lio['mapping']['extrinsic_R'],
            }],
        ),
        Node(
            package='rm_live_nav',
            executable='gimbal_tf_bridge',
            output='screen',
            parameters=[{'mounting_config': str(mounting_path)}],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='pb_lidar_on_yaw',
            arguments=[
                '--x', str(mounting.lidar_translation[0]),
                '--y', str(mounting.lidar_translation[1]),
                '--z', str(mounting.lidar_translation[2]),
                '--roll', str(mounting.lidar_rpy[0]),
                '--pitch', str(mounting.lidar_rpy[1]),
                '--yaw', str(mounting.lidar_rpy[2]),
                '--frame-id', 'gimbal_yaw',
                '--child-frame-id', 'front_mid360',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='pb_odom_alias',
            arguments=['--frame-id', 'camera_init', '--child-frame-id', 'odom'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='pb_base_link_alias',
            arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
        ),
        Node(
            package='small_gicp_relocalization',
            executable='small_gicp_relocalization_node',
            name='small_gicp_relocalization',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'num_threads': 4,
                'num_neighbors': 20,
                'global_leaf_size': 0.20,
                'registered_leaf_size': 0.15,
                'max_dist_sq': 0.25,
                'max_registration_iterations': 30,
                'min_correspondence_ratio': 0.50,
                'min_near_inlier_ratio': 0.35,
                'max_median_error': 0.195,
                'max_step_translation': 0.40,
                'max_step_rotation_deg': 5.0,
                'map_frame': 'map',
                'odom_frame': 'camera_init',
                'base_frame': 'base_footprint',
                'robot_base_frame': 'base_footprint',
                'lidar_frame': 'base_footprint',
                'prior_pcd_file': str(map_dir / 'map.pcd'),
                'input_cloud_topic': '/live/cloud',
                'init_pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            }],
        ),
        Node(
            package='terrain_analysis',
            executable='terrainAnalysis',
            name='terrain_analysis',
            output='screen',
            parameters=[nav2_params],
            remappings=[
                ('lidar_odometry', '/live/odometry'),
                ('registered_scan', '/live/cloud'),
            ],
        ),
        Node(
            package='terrain_analysis_ext',
            executable='terrainAnalysisExt',
            name='terrain_analysis_ext',
            output='screen',
            parameters=[nav2_params],
            remappings=[
                ('lidar_odometry', '/live/odometry'),
                ('registered_scan', '/live/cloud'),
            ],
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': str(map_dir / 'map.yaml'), 'frame_id': 'map'}],
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_params],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_params],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_params],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_params, {'default_nav_to_pose_bt_xml': navigate_bt}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='pb_lifecycle',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'map_server',
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                ],
            }],
        ),
        Node(
            package='rm_chassis_comm',
            executable='chassis_node',
            name='chassis_comm',
            output='screen',
            # Nav2 still publishes /cmd_vel.  The scanner is the only writer
            # to /chassis_cmd_vel, so it can hold a zero command until the
            # forward corridor has fresh, sufficient lidar evidence.
            remappings=[('cmd_vel', '/chassis_cmd_vel')],
            parameters=[{
                'connect': True,
                'enabled': False,
                'route': 2,
                'serial_port': serial_port,
                'send_hz': 50,
                'command_timeout_ms': 200,
                'feedback_timeout_ms': 400,
                'max_linear_speed': 1.0,
                'max_angular_speed': 2.8,
                'frame_id': 'base_footprint',
                'use_stamped_commands': False,
                'require_frame_ready': False,
                'require_gimbal_state': True,
                'require_pitch_joint': False,
                'gimbal_state_timeout_ms': 400,
                'sp_proxy_enabled': True,
            }],
        ),
        Node(
            package='rm_live_nav',
            executable='gimbal_scanner',
            name='gimbal_scanner',
            output='screen',
            parameters=[{
                'enabled': ParameterValue(
                    LaunchConfiguration('gimbal_scan_enabled'), value_type=bool),
            }],
        ),
    ])
