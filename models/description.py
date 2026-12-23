"""从本机机械模型生成 Gazebo 描述及同源 ROS TF 描述。"""

from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import yaml


def element(parent, tag, text=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if text is not None:
        child.text = str(text)
    return child


def plugin(parent, name, **parameters):
    result = element(parent, 'plugin', filename=f'gz-sim-{name}-system',
                     name='gz::sim::systems::' + ''.join(word.title() for word in name.split('-')))
    for key, value in parameters.items():
        element(result, key, value)
    return result


def inertial(link, mass, moment):
    inertia = element(link, 'inertial')
    element(inertia, 'mass', value=str(mass))
    element(inertia, 'inertia', ixx=str(moment), ixy='0', ixz='0',
            iyy=str(moment), iyz='0', izz=str(moment))


def origin(parent, xyz, rpy='0 0 0'):
    return element(parent, 'origin', xyz=xyz, rpy=rpy)


def wheel_geometry(robot, spec):
    for side in ('left', 'right'):
        joint = robot.find(f"./joint[@name='{side}_wheel_joint']")
        link = robot.find(f"./link[@name='{joint.find('child').get('link')}']")
        if side == 'right' and spec.get('reverse_right_axis'):
            joint.find('axis').set('xyz', '0 0 -1')
        for previous in link.findall('collision'):
            link.remove(previous)
        collision = element(link, 'collision', name='tire')
        if spec['axle'] == 'y':
            origin(collision, '0 0 0', '1.5707963267948966 0 0')
        else:
            origin(collision, f"0 0 {spec['tire_offset']}")
        element(element(collision, 'geometry'), 'cylinder',
                radius=str(spec['radius']), length=str(spec['wheel_width']))
        friction = element(robot, 'gazebo', reference=link.get('name'))
        element(friction, 'mu1', 0.9)
        element(friction, 'mu2', 0.9)


def support_geometry(robot, spec):
    # 球形低摩擦支点在静止时与两驱动轮相切，旧 CAD 脚轮仅保留外观。
    for joint in robot.findall('joint'):
        if joint.get('name').startswith('caster'):
            joint.set('type', 'fixed')
            link = robot.find(f"./link[@name='{joint.find('child').get('link')}']")
            for collision in link.findall('collision'):
                link.remove(collision)
    link = element(robot, 'link', name='sim_support')
    inertial(link, 0.001, 1e-7)
    radius = 0.008
    collision = element(link, 'collision', name='support')
    element(element(collision, 'geometry'), 'sphere', radius=str(radius))
    joint = element(robot, 'joint', name='sim_support_joint', type='fixed')
    element(joint, 'parent', link='base_link')
    element(joint, 'child', link='sim_support')
    origin(joint, f"{spec['support_x']} 0 {radius - spec['radius']}")
    gazebo = element(robot, 'gazebo', reference='sim_support')
    element(element(robot, 'gazebo', reference='sim_support_joint'), 'preserveFixedJoint', 'true')
    element(gazebo, 'mu1', 0.001)
    element(gazebo, 'mu2', 0.001)


def add_sensors(robot, name):
    for link_name, joint_name, sensor_type, topic, rate in (
        ('laser', 'lidar_joint', 'gpu_lidar', 'scan', 10),
        ('imu_link', 'imu_joint', 'imu', 'imu', 50),
    ):
        link = robot.find(f"./link[@name='{link_name}']")
        if link.find('inertial') is None:
            inertial(link, 0.001, 1e-7)
        element(element(robot, 'gazebo', reference=joint_name), 'preserveFixedJoint', 'true')
        gazebo = element(robot, 'gazebo', reference=link_name)
        sensor = element(gazebo, 'sensor', name=topic, type=sensor_type)
        element(sensor, 'always_on', 'true')
        element(sensor, 'update_rate', rate)
        element(sensor, 'topic', f'/model/{name}/{topic}')
        element(sensor, 'gz_frame_id', f'{name}/{link_name}')
        if topic == 'scan':
            lidar = element(sensor, 'lidar')
            horizontal = element(element(lidar, 'scan'), 'horizontal')
            for key, value in (('samples', 720), ('resolution', 1),
                               ('min_angle', -3.14159265359), ('max_angle', 3.14159265359)):
                element(horizontal, key, value)
            distance = element(lidar, 'range')
            element(distance, 'min', 0.12)
            element(distance, 'max', 8.0)
            element(distance, 'resolution', 0.01)
        else:
            element(sensor, 'imu')


def make_model(workdir, spec, source, name, pose, visibility):
    xacro = source / 'urdf' / spec['xacro']
    geometry = yaml.safe_load((source / 'config/geometry.yaml').read_text(encoding='utf-8'))
    arguments = [f'{key}:={value}' for key, value in geometry.items() if key.startswith(('laser_', 'imu_'))]
    expanded = subprocess.check_output(['xacro', str(xacro), 'prefix:=simulation', *arguments], text=True)
    robot = ET.fromstring(expanded)
    robot.set('name', name)
    for link in robot.findall('link'):
        link.set('name', link.get('name').removeprefix('simulation/'))
    for reference in (*robot.findall('./joint/parent'), *robot.findall('./joint/child')):
        reference.set('link', reference.get('link').removeprefix('simulation/'))
    for mesh in robot.iter('mesh'):
        uri = mesh.get('filename')
        if not uri.startswith('package://') or '/meshes/' not in uri:
            raise ValueError(f'模型网格 URI 无法解析: {uri}')
        path = source / 'meshes' / uri.split('/meshes/', 1)[1]
        if not path.is_file():
            raise ValueError(f'缺少本机模型网格: {path}')
        mesh.set('filename', str(path))
    # 网格可能低于轮胎接地点，物理碰撞使用抬高后的底盘包络。
    chassis = robot.find("./link[@name='chassis']")
    for link in robot.findall('link'):
        if link.get('name') in ('chassis', 'chassis_inertia'):
            for old in link.findall('collision'):
                link.remove(old)
    collision = element(chassis, 'collision', name='sim_chassis')
    origin(collision, f"{spec['body_x']} 0 0.030")
    element(element(collision, 'geometry'), 'box', size=spec['body_size'])
    wheel_geometry(robot, spec)
    support_geometry(robot, spec)
    add_sensors(robot, name)
    gazebo = element(robot, 'gazebo')
    plugin(gazebo, 'diff-drive', left_joint='left_wheel_joint', right_joint='right_wheel_joint',
           wheel_separation=spec['separation'], wheel_radius=spec['radius'],
           topic=f'/model/{name}/cmd_vel', odom_topic=f'/model/{name}/odometry',
           tf_topic=f'/model/{name}/odometry_tf', frame_id=f'{name}/odom',
           child_frame_id=f'{name}/base_link', odom_publish_frequency=30)
    plugin(gazebo, 'pose-publisher', publish_link_pose='false', publish_sensor_pose='false',
           publish_collision_pose='false', publish_visual_pose='false',
           publish_nested_model_pose='false', publish_model_pose='true',
           use_pose_vector_msg='true', update_frequency=30)
    joints = plugin(gazebo, 'joint-state-publisher', update_rate=30, topic=f'/model/{name}/joint_state')
    for side in ('left', 'right'):
        element(joints, 'joint_name', f'{side}_wheel_joint')

    xml = ET.tostring(robot, encoding='unicode')
    model_path = workdir / f'{name}.urdf'
    model_path.write_text(xml, encoding='utf-8')
    converted = subprocess.run(['gz', 'sdf', '-p', str(model_path)], check=True,
                               capture_output=True, text=True)
    if converted.stderr:
        print(converted.stderr, end='')
    model = ET.fromstring(converted.stdout).find('model')
    if model is None or len(model.findall('joint')) < 2 or len(model.findall('.//sensor')) != 2:
        raise ValueError(f'{name} 的 SDF 转换丢失关节或传感器')
    for visual in model.findall('.//visual'):
        element(visual, 'visibility_flags', visibility)
    element(model.find(".//sensor[@name='scan']/lidar"), 'visibility_mask', 0xFFFFFFFF ^ visibility)
    for link in model.findall('link'):
        name_of_link = link.get('name')
        if name_of_link not in ('sim_support', 'left_wheel_link', 'right_wheel_link'):
            continue
        for collision in link.findall('collision'):
            surface = collision.find('surface')
            if surface is None:
                surface = element(collision, 'surface')
            friction = surface.find('friction')
            if friction is None:
                friction = element(surface, 'friction')
            ode = friction.find('ode')
            if ode is None:
                ode = element(friction, 'ode')
            coefficient = '0.001' if name_of_link == 'sim_support' else '1.0'
            for key in ('mu', 'mu2'):
                item = ode.find(key)
                if item is None:
                    item = element(ode, key)
                item.text = coefficient
    element(model, 'pose', ' '.join(str(value) for value in pose))
    # RSP 端不解析视觉网格，但 RViz 需要 file URI。
    for mesh in robot.iter('mesh'):
        mesh.set('filename', Path(mesh.get('filename')).as_uri())
    return model, ET.tostring(robot, encoding='unicode')
