"""室内测距、碰撞、建图和 Nav2 目标验收。"""
import argparse
import json
import math
import time

from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from slam_toolbox.srv import SaveMap

from probe import Probe, delta


def map_and_save(probe, name, prefix):
    probe.subscribe(OccupancyGrid, '/map',
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    probe.wait(lambda: '/map' in probe.latest, timeout=30)
    start = probe.state(name)
    probe.elapsed(5, v=0.13)
    probe.elapsed(3, w=0.45)
    probe.elapsed(4, v=0.13)
    probe.elapsed(2)
    grid = probe.latest['/map']
    occupied = sum(value >= 65 for value in grid.data)
    free = sum(value == 0 for value in grid.data)
    print(json.dumps(dict(start=start, end=probe.state(name),
                          width=grid.info.width, height=grid.info.height,
                          occupied=occupied, free=free)), flush=True)
    assert occupied > 30 and free > 200
    client = probe.node.create_client(SaveMap, '/slam_toolbox/save_map')
    assert client.wait_for_service(timeout_sec=8)
    request = SaveMap.Request()
    request.name.data = prefix
    saved = client.call_async(request)
    probe.wait(saved.done, timeout=20)
    print(f'SaveMap result={saved.result().result}', flush=True)
    assert saved.result().result == 0


def navigate(probe, name):
    client = ActionClient(probe.node, NavigateToPose, '/navigate_to_pose')
    assert client.wait_for_server(timeout_sec=35)
    probe.wait(lambda: probe.tf.can_transform('map', f'{name}/base_link', rclpy.time.Time()), timeout=35)
    lifecycle = probe.node.create_client(GetState, '/bt_navigator/get_state')
    assert lifecycle.wait_for_service(timeout_sec=20)
    deadline = time.monotonic() + 40
    while True:
        state = lifecycle.call_async(GetState.Request())
        probe.wait(state.done, timeout=5)
        if state.result().current_state.label == 'active':
            break
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Nav2 not active: {state.result().current_state.label}')
        for _ in range(50):
            probe.spin()
    start = probe.state(name)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = probe.node.get_clock().now().to_msg()
    goal.pose.pose.position.x = 0.48
    goal.pose.pose.position.y = 0.05
    goal.pose.pose.orientation.w = 1.0
    accepted = client.send_goal_async(goal)
    probe.wait(accepted.done, timeout=12)
    assert accepted.result().accepted
    result = accepted.result().get_result_async()
    probe.wait(result.done, timeout=65)
    status = result.result().status
    for _ in range(100):
        probe.spin()
    end = probe.state(name)
    localized = probe.tf.lookup_transform('map', f'{name}/base_link', rclpy.time.Time()).transform
    error = math.hypot(localized.translation.x - 0.48, localized.translation.y - 0.05)
    print(json.dumps(dict(status=status, map_goal_error_m=error, start=start, end=end)), flush=True)
    assert status == GoalStatus.STATUS_SUCCEEDED and error < 0.15
    assert delta(start, end) > 0.25 and abs(end['v']) < 0.015 and abs(end['w']) < 0.03


def collision(probe):
    name = 'mini2'
    probe.sensors(name)
    start = probe.state(name)
    probe.elapsed(3, v=0.12)
    contact = probe.state(name)
    probe.elapsed(2, v=0.12)
    pushing = probe.state(name)
    probe.elapsed(1)
    stopped = probe.state(name)
    print(json.dumps(dict(start=start, contact=contact, pushing=pushing, stopped=stopped)), flush=True)
    assert 0.08 < delta(start, contact) < 0.32
    assert delta(contact, pushing) < 0.03 and delta(pushing, stopped) < 0.01


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('mapping', 'navigation', 'collision'))
    parser.add_argument('--name', choices=('mini1', 'mini2'))
    parser.add_argument('--map-prefix', default='room_map')
    args = parser.parse_args()
    rclpy.init()
    name = args.name or ('mini2' if args.mode == 'collision' else 'mini1')
    probe = Probe([name])
    try:
        probe.wait(lambda: all(key in probe.latest for key in
                   ('/clock', f'/{name}/ground_truth', f'/{name}/odom',
                    f'/{name}/scan', f'/{name}/imu', f'/{name}/joint_states')))
        if args.mode == 'mapping':
            map_and_save(probe, name, args.map_prefix)
        elif args.mode == 'navigation':
            navigate(probe, name)
        else:
            collision(probe)
        print('PASS', flush=True)
    finally:
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
