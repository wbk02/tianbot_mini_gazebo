"""供跟随验证使用，将 Gazebo 实体位姿转换成独立的共同坐标系。"""

import sys

from geometry_msgs.msg import PoseArray, TransformStamped
import rclpy
from tf2_ros import TransformBroadcaster


def main():
    names = sys.argv[1:3]
    rclpy.init(args=sys.argv[3:])
    node = rclpy.create_node('sim_ground_truth_tf')
    broadcaster = TransformBroadcaster(node)

    def receive(message, name):
        if len(message.poses) != 1:
            return
        pose = message.poses[0]
        transform = TransformStamped()
        transform.header = message.header
        transform.header.frame_id = 'sim_world'
        transform.child_frame_id = f'{name}/sim_body'
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        broadcaster.sendTransform(transform)

    def callback(name):
        def on_pose(message):
            receive(message, name)
        return on_pose

    for name in names:
        node.create_subscription(PoseArray, f'/{name}/ground_truth', callback(name), 10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
