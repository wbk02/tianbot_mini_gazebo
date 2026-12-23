"""采集 Gazebo ground truth 与 ROS 传感器，并执行空场和跟随验收。"""
import argparse
from collections import Counter
import json
import math
import time

from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def stamp(value):
    return value.sec + value.nanosec / 1e9


def planar(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return [pose.position.x, pose.position.y, yaw]


class Probe:
    def __init__(self, names):
        self.node = rclpy.create_node('mini_sim_probe', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.latest = {}
        self.count = Counter()
        self.odom_sources = {name: set() for name in names}
        for name in names:
            for key, message in (('odom', Odometry), ('scan', LaserScan), ('imu', Imu),
                                 ('joint_states', JointState), ('ground_truth', PoseArray)):
                topic = f'/{name}/{key}'
                self.subscribe(message, topic)
        self.subscribe(Clock, '/clock')
        self.subscribe(String, '/abc_swarm_sim/mini2_follow/status',
                       QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)
        self.pub = self.node.create_publisher(Twist, f'/{names[0]}/cmd_vel', 10)
        self.permit = self.node.create_publisher(Bool, '/abc_swarm_sim/follower/permit', 10)

    def on_tf(self, message, info):
        for transform in message.transforms:
            name = transform.header.frame_id.removesuffix('/odom')
            if name in self.odom_sources and transform.child_frame_id == f'{name}/base_link':
                self.odom_sources[name].add(bytes(info.get('publisher_gid') or b''))

    def subscribe(self, message, topic, qos=qos_profile_sensor_data):
        def receive(data):
            self.latest[topic] = data
            self.count[topic] += 1
        self.node.create_subscription(message, topic, receive, qos)

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait(self, predicate, timeout=25):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'超时，已收到: {dict(self.count)}')
            self.spin()

    def elapsed(self, duration, v=0.0, w=0.0, permit=None):
        target = stamp(self.latest['/clock'].clock) + duration
        limit = time.monotonic() + max(15, duration * 8)
        last = 0
        while stamp(self.latest['/clock'].clock) < target:
            now = time.monotonic()
            if now > limit:
                raise RuntimeError('仿真时间推进超时')
            if now - last > 0.05:
                command = Twist()
                command.linear.x = v
                command.angular.z = w
                self.pub.publish(command)
                if permit is not None:
                    self.permit.publish(Bool(data=permit))
                last = now
            self.spin()

    def state(self, name):
        odom = self.latest[f'/{name}/odom']
        return {'ground_truth': planar(self.latest[f'/{name}/ground_truth'].poses[0]),
                'odom': planar(odom.pose.pose), 'v': odom.twist.twist.linear.x,
                'w': odom.twist.twist.angular.z}

    def sensors(self, name):
        scan = self.latest[f'/{name}/scan']
        imu = self.latest[f'/{name}/imu']
        joints = self.latest[f'/{name}/joint_states']
        for frame in ('laser', 'imu_link', 'left_wheel_link', 'right_wheel_link'):
            self.wait(lambda: self.tf.can_transform(f'{name}/odom', f'{name}/{frame}',
                                                    rclpy.time.Time()))
        finite = [value for value in scan.ranges if math.isfinite(value)]
        out = {'scan_frame': scan.header.frame_id, 'scan_stamp': stamp(scan.header.stamp),
               'scan_count': len(scan.ranges), 'finite_count': len(finite),
               'nearest_m': min(finite), 'imu_frame': imu.header.frame_id,
               'imu_stamp': stamp(imu.header.stamp), 'accel_z': imu.linear_acceleration.z,
               'joint_stamp': stamp(joints.header.stamp), 'joints': list(joints.name),
               'odom_tf_writers': len(self.odom_sources[name]),
               'clock_writers': self.node.count_publishers('/clock')}
        print(json.dumps({name: out}), flush=True)
        assert out['scan_frame'] == f'{name}/laser'
        assert out['imu_frame'] == f'{name}/imu_link'
        assert out['scan_count'] == 720 and abs(out['accel_z'] - 9.81) < 2
        assert out['odom_tf_writers'] == out['clock_writers'] == 1


def delta(a, b):
    return math.dist(a['ground_truth'][:2], b['ground_truth'][:2])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('names', nargs='+')
    parser.add_argument('--follow', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    probe = Probe(args.names)
    keys = [f'/{name}/{topic}' for name in args.names
            for topic in ('odom', 'scan', 'imu', 'joint_states', 'ground_truth')]
    try:
        probe.wait(lambda: all(key in probe.latest for key in (*keys, '/clock')))
        leader = args.names[0]
        probe.elapsed(0.5, permit=True if args.follow else None)
        start = {name: probe.state(name) for name in args.names}
        for name in args.names:
            probe.sensors(name)
        permit = True if args.follow else None
        probe.elapsed(3, v=0.1, permit=permit)
        straight = {name: probe.state(name) for name in args.names}
        probe.elapsed(2, v=0.055 if args.follow else 0.0, w=0.4, permit=permit)
        turned = {name: probe.state(name) for name in args.names}
        probe.elapsed(1.5, permit=permit)
        stopped = {name: probe.state(name) for name in args.names}
        if args.follow:
            probe.elapsed(3, v=0.08, permit=True)
            before_fault = {name: probe.state(name) for name in args.names}
            # 暂停 Gazebo 后所有 Gazebo 源反馈停止。ABC 的 steady timer 仍会停车。
            import subprocess
            subprocess.run(['gz', 'service', '-s', '/world/empty/control',
                            '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '3000', '--req', 'pause: true'], check=True)
            status_key = '/abc_swarm_sim/mini2_follow/status'
            def feedback_expired():
                probe.permit.publish(Bool(data=True))
                return (status_key in probe.latest
                        and 'restart required' in probe.latest[status_key].data)

            probe.wait(feedback_expired, timeout=8)
            fault = probe.latest[status_key].data
            subprocess.run(['gz', 'service', '-s', '/world/empty/control',
                            '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '3000', '--req', 'pause: false'], check=True)
            probe.elapsed(0.8, permit=False)
            after_fault = {name: probe.state(name) for name in args.names}
            print(json.dumps(dict(fault=fault, before_fault=before_fault, after_fault=after_fault)), flush=True)
            assert abs(after_fault[args.names[1]]['v']) < 0.015
        probe.elapsed(1.0)
        final = {name: probe.state(name) for name in args.names}
        print(json.dumps(dict(start=start, straight=straight, turned=turned, stopped=stopped,
                              final=final, samples=dict(probe.count))), flush=True)
        assert 0.20 < delta(start[leader], straight[leader]) < 0.38
        assert 0.45 < turned[leader]['ground_truth'][2] - straight[leader]['ground_truth'][2] < 1.1
        stationary = after_fault if args.follow else stopped
        assert delta(stationary[leader], final[leader]) < 0.01
        if args.follow:
            assert 'odometry' in fault or 'pose' in fault
            assert delta(stationary[args.names[1]], final[args.names[1]]) < 0.01
        if len(args.names) == 2:
            follower = args.names[1]
            if args.follow:
                assert 0.12 < delta(start[follower], straight[follower]) < 0.45
                lp, fp = straight[leader]['ground_truth'], straight[follower]['ground_truth']
                assert 0.30 < math.dist(lp[:2], fp[:2]) < 0.72
                assert abs(stopped[follower]['v']) < 0.06
            else:
                assert delta(start[follower], final[follower]) < 0.01
        print('PASS', flush=True)
    finally:
        probe.pub.publish(Twist())
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
