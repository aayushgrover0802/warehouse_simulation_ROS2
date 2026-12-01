"""Publishes a synthetic arm moving in a circle on /human_arm/keypoints.

Lets you test mapper + simulator without a camera or MediaPipe.
Coordinates are MediaPipe-world style: x right, y DOWN, z away from camera.
"""
import math

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node


class FakeKeypointsNode(Node):
    def __init__(self):
        super().__init__('fake_keypoints_node')
        self.pub = self.create_publisher(PoseArray, 'human_arm/keypoints', 10)
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(1.0 / 30.0, self.tick)

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        w = 2.0 * math.pi * 0.15  # one loop every ~7 s
        shoulder = (0.0, -0.40, 0.0)
        # Wrist sweeps a loop in front of the body (toward camera = -z), moving
        # left/right, up/down (around shoulder height) and in/out.
        wrist = (0.22 * math.sin(w * t),
                 -0.40 - 0.05 - 0.15 * math.cos(w * t),
                 -0.30 + 0.12 * math.sin(2.0 * w * t))
        elbow = ((shoulder[0] + wrist[0]) / 2.0,
                 (shoulder[1] + wrist[1]) / 2.0 + 0.08,
                 (shoulder[2] + wrist[2]) / 2.0)
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        for x, y, z in (shoulder, elbow, wrist):
            p = Pose()
            p.position.x, p.position.y, p.position.z = x, y, z
            p.orientation.w = 1.0
            msg.poses.append(p)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeKeypointsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
