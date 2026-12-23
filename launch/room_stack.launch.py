"""为已启动的室内单车仿真选择建图或定位与导航。"""

import os
from pathlib import Path
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
import yaml


def stack(context):
    name, mode, map_file = (LaunchConfiguration(key).perform(context)
                            for key in ('name', 'mode', 'map'))
    if (os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.environ.get('ROS_DOMAIN_ID', '0') == '0'
            or os.environ.get('ROS_STATIC_PEERS')):
        raise ValueError('Select the isolated simulation ROS domain before starting the stack')
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', name):
        raise ValueError('Invalid robot namespace')
    temporary = tempfile.TemporaryDirectory(prefix='mini-room-stack-')
    params = Path(temporary.name) / 'params.yaml'

    if mode == 'mapping':
        share = Path(get_package_share_directory('slam_toolbox'))
        config = yaml.safe_load((share / 'config/mapper_params_online_async.yaml').read_text())
        config['slam_toolbox']['ros__parameters'].update(
            odom_frame=f'{name}/odom', base_frame=f'{name}/base_link',
            scan_topic=f'/{name}/scan', max_laser_range=8.0,
            min_laser_range=0.16, minimum_travel_distance=0.12,
            minimum_travel_heading=0.12, map_update_interval=1.0)
        launch_path = share / 'launch/online_async_launch.py'
        arguments = {'slam_params_file': str(params), 'use_sim_time': 'true'}
        actions = []
    elif mode == 'navigation':
        map_path = Path(map_file).expanduser().resolve()
        if not map_path.is_file():
            raise ValueError('navigation requires map:=<saved map.yaml>')
        share = Path(get_package_share_directory('nav2_bringup'))
        config = yaml.safe_load((share / 'params/nav2_params.yaml').read_text())

        def replace_topics(value):
            if isinstance(value, dict):
                return {key: replace_topics(item) for key, item in value.items()}
            if isinstance(value, list):
                return [replace_topics(item) for item in value]
            if isinstance(value, str):
                return {
                    'base_link': f'{name}/base_link', 'base_footprint': f'{name}/base_link',
                    'odom': f'{name}/odom', '/odom': f'/{name}/odom',
                    'scan': f'/{name}/scan', '/scan': f'/{name}/scan',
                }.get(value, value)
            return value

        def parameters(node):
            return config[node]['ros__parameters']

        # odom 同时用作 frame 和 topic，用绝对话题覆盖消费端。
        config = replace_topics(config)
        for node in ('bt_navigator', 'velocity_smoother'):
            parameters(node)['odom_topic'] = f'/{name}/odom'
        parameters('amcl').update(set_initial_pose=True,
                                  initial_pose=dict(x=0.0, y=0.0, z=0.0, yaw=0.0))
        controller = parameters('controller_server')
        controller['progress_checker'].update(required_movement_radius=0.06, movement_time_allowance=20.0)
        controller['general_goal_checker'].update(xy_goal_tolerance=0.12, yaw_goal_tolerance=0.18)
        controller['FollowPath'] = {
            'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'desired_linear_vel': 0.13, 'lookahead_dist': 0.30,
            'rotate_to_heading_angular_vel': 0.5, 'max_angular_accel': 1.0,
        }
        for costmap in ('local_costmap', 'global_costmap'):
            config[costmap][costmap]['ros__parameters']['robot_radius'] = 0.15
        parameters('velocity_smoother').update(max_velocity=[0.16, 0.0, 0.7],
                                               min_velocity=[-0.13, 0.0, -0.7])
        parameters('collision_monitor')['cmd_vel_out_topic'] = f'/{name}/cmd_vel'
        launch_path = share / 'launch/bringup_launch.py'
        arguments = {'map': str(map_path), 'params_file': str(params),
                     'use_sim_time': 'true', 'autostart': 'true', 'use_composition': 'False'}
        actions = [SetRemap(src='/cmd_vel', dst=f'/{name}/cmd_vel')]
    else:
        raise ValueError('mode must be mapping or navigation')
    params.write_text(yaml.safe_dump(config), encoding='utf-8')
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_path)),
                                            launch_arguments=arguments.items()))
    return [RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: temporary.cleanup())),
            GroupAction(actions)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='mini1'),
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('map', default_value=''),
        OpaqueFunction(function=stack),
    ])
