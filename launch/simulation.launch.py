"""在一个 Harmonic 世界中启动一台或两台 Mini。"""

import importlib.util
import math
import os
from pathlib import Path
import re
import tempfile
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.actions import EmitEvent
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def simulation(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') not in ('LOCALHOST', 'OFF'):
        raise ValueError('Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST for simulation.')
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0' or not os.environ.get('GZ_PARTITION'):
        raise ValueError('Set an isolated nonzero ROS_DOMAIN_ID and GZ_PARTITION.')
    if os.environ.get('ROS_STATIC_PEERS'):
        raise ValueError('Clear ROS_STATIC_PEERS for simulation.')

    share = Path(get_package_share_directory('tianbot_mini_sim'))
    loader = importlib.util.spec_from_file_location('description', share / 'models/description.py')
    description = importlib.util.module_from_spec(loader)
    loader.loader.exec_module(description)
    models = yaml.safe_load((share / 'config/models.yaml').read_text(encoding='utf-8'))
    assets = Path(arg('asset_root')).expanduser().resolve()

    if arg('world') not in ('empty', 'room_mini'):
        raise ValueError('world must be empty or room_mini')
    world = ET.parse(share / 'worlds' / f"{arg('world')}.sdf")
    scene = world.find('world')
    for system in ('physics', 'user-commands', 'scene-broadcaster', 'imu'):
        description.plugin(scene, system)
    description.plugin(scene, 'sensors', render_engine='ogre2')

    # 世界文件要保留到 Gazebo 结束，退出时清理。
    temporary = tempfile.TemporaryDirectory(prefix='tianbot-mini-sim-')
    directory = Path(temporary.name)
    names = []
    nodes = []
    bridges = []

    def bridge(ros, gz, ros_type, gz_type, direction, qos=None):
        mapping = dict(ros_topic_name=ros, gz_topic_name=gz, ros_type_name=ros_type,
                       gz_type_name=f'gz.msgs.{gz_type}', direction=direction, subscriber_queue=1, publisher_queue=1)
        if qos:
            mapping['qos_profile'] = qos
        bridges.append(mapping)

    bridge('/clock', f"/world/{scene.get('name')}/clock", 'rosgraph_msgs/msg/Clock',
           'Clock', 'GZ_TO_ROS', 'CLOCK')
    for suffix in ('', '2'):
        variant = arg(f'model{suffix}')
        if suffix and variant == 'none':
            continue
        name = arg(f'name{suffix}')
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', name) or name in names:
            raise ValueError(f'Invalid or duplicate robot name: {name}')
        names.append(name)
        if variant not in models:
            raise ValueError(f'Unknown model: {variant}')
        spec = models[variant]
        x, y, yaw = [float(arg(f'{field}{suffix}')) for field in ('x', 'y', 'yaw')]
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError('Spawn pose must be finite')
        model, urdf = description.make_model(
            directory, spec, assets / spec['source'], name,
            (x, y, spec['radius'] + 0.002, 0, 0, yaw), 1 << len(names))
        scene.append(model)
        ros, gz = f'/{name}', f'/model/{name}'
        bridge(f'{ros}/cmd_vel', f'{gz}/cmd_vel', 'geometry_msgs/msg/Twist', 'Twist', 'ROS_TO_GZ')
        bridge(f'{ros}/odom', f'{gz}/odometry', 'nav_msgs/msg/Odometry', 'Odometry', 'GZ_TO_ROS')
        bridge(f'{ros}/scan', f'{gz}/scan', 'sensor_msgs/msg/LaserScan', 'LaserScan', 'GZ_TO_ROS', 'SENSOR_DATA')
        bridge(f'{ros}/imu', f'{gz}/imu', 'sensor_msgs/msg/Imu', 'IMU', 'GZ_TO_ROS', 'SENSOR_DATA')
        bridge(f'{ros}/joint_states', f'{gz}/joint_state', 'sensor_msgs/msg/JointState', 'Model', 'GZ_TO_ROS')
        bridge(f'{ros}/ground_truth', f'{gz}/pose', 'geometry_msgs/msg/PoseArray', 'Pose_V', 'GZ_TO_ROS')
        bridge('/tf', f'{gz}/odometry_tf', 'tf2_msgs/msg/TFMessage', 'Pose_V', 'GZ_TO_ROS')
        nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                          namespace=name, output='screen', parameters=[{
                              'robot_description': ParameterValue(urdf, value_type=str),
                              'frame_prefix': f'{name}/', 'use_sim_time': True,
                          }]))

    if arg('follow') == 'true':
        if len(names) != 2:
            raise ValueError('follow requires two robots')
        leader, follower = names
        nodes.append(ExecuteProcess(
            cmd=[sys.executable, str(share / 'models/ground_truth_tf.py'), leader, follower],
            output='screen'))
        nodes.append(Node(
            package='abc_swarm', executable='mini2_follow.py', namespace='abc_swarm_sim',
            output='screen', parameters=[{
                'live': False, 'use_sim_time': True, 'common_frame': 'sim_world',
                'leader_frame': f'{leader}/sim_body', 'follower_frame': f'{follower}/sim_body',
            }], remappings=[
                ('leader/odom', f'/{leader}/odom'),
                ('/abc_swarm_sim/follower/command', f'/{follower}/cmd_vel'),
            ]))

    world_path = directory / 'world.sdf'
    world.write(world_path, encoding='utf-8', xml_declaration=True)
    bridge_path = directory / 'bridge.yaml'
    bridge_path.write_text(yaml.safe_dump(bridges), encoding='utf-8')
    server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '3', *([] if arg('gui') == 'true'
             else ['-s']), str(world_path)], output='screen')
    bridge_node = Node(package='ros_gz_bridge', executable='parameter_bridge',
                       name='mini_sim_bridge', output='screen',
                       parameters=[{'config_file': str(bridge_path)}])
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: temporary.cleanup())),
        RegisterEventHandler(OnProcessExit(target_action=server, on_exit=[
            EmitEvent(event=Shutdown(reason='Gazebo exited')),
        ])),
        server, bridge_node, *nodes,
    ]


def generate_launch_description():
    arguments = {
        'asset_root': str(Path.home() / 'projects/tianbot-mini-v1.5/develop'),
        'world': 'empty', 'gui': 'false', 'follow': 'false',
        'model': 'mini1', 'name': 'mini1', 'x': '0', 'y': '0', 'yaw': '0',
        'model2': 'none', 'name2': 'mini2', 'x2': '-0.5', 'y2': '0', 'yaw2': '0',
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in arguments.items()),
        OpaqueFunction(function=simulation),
    ])
