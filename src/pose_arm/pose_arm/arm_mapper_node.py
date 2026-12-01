"""Human keypoints -> end-effector target for the Panda.

Subscribes  /human_arm/keypoints  geometry_msgs/PoseArray [shoulder, elbow, wrist]
Publishes   /arm/target_pose      geometry_msgs/PoseStamped (frame panda_link0)
            /human_arm/elbow_angle std_msgs/Float32 (degrees)
            /arm/target_marker    visualization_msgs/Marker (for RViz)
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker
from geometry_msgs.msg import PoseArray

from .mapping import ArmMapper, elbow_angle_deg


class ArmMapperNode(Node):
    def __init__(self):
        super().__init__('arm_mapper_node')
        self.declare_parameter('center', [0.45, 0.0, 0.40])
        self.declare_parameter('neutral', [0.25, 0.0, 0.10])
        self.declare_parameter('gain', 1.2)
        self.declare_parameter('lo', [0.25, -0.35, 0.10])
        self.declare_parameter('hi', [0.58, 0.35, 0.52])
        self.declare_parameter('signs', [1.0, 1.0, 1.0])
        self.declare_parameter('mincutoff', 1.0)
        self.declare_parameter('beta', 2.0)

        gp = lambda n: self.get_parameter(n).value
        self.mapper = ArmMapper(
            center=gp('center'), neutral=gp('neutral'), gain=gp('gain'),
            lo=gp('lo'), hi=gp('hi'), signs=gp('signs'),
            mincutoff=gp('mincutoff'), beta=gp('beta'))

        self.sub = self.create_subscription(
            PoseArray, 'human_arm/keypoints', self.on_keypoints, 10)
        self.pub_target = self.create_publisher(PoseStamped, 'arm/target_pose', 10)
        self.pub_angle = self.create_publisher(Float32, 'human_arm/elbow_angle', 10)
        self.pub_marker = self.create_publisher(Marker, 'arm/target_marker', 10)
        self._last_t = None

    def on_keypoints(self, msg):
        if len(msg.poses) < 3:
            return
        pts = [(p.position.x, p.position.y, p.position.z) for p in msg.poses[:3]]
        shoulder, elbow, wrist = pts

        t = self.get_clock().now().nanoseconds * 1e-9
        # Tracking was lost for a while -> restart the filter so it doesn't glide.
        if self._last_t is not None and t - self._last_t > 0.5:
            self.mapper.reset()
        self._last_t = t

        target = self.mapper.update(shoulder, wrist, t)

        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'panda_link0'
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, target)
        out.pose.orientation.x = 1.0  # gripper pointing down (fixed)
        self.pub_target.publish(out)

        self.pub_angle.publish(Float32(data=elbow_angle_deg(shoulder, elbow, wrist)))

        m = Marker()
        m.header = out.header
        m.ns, m.id = 'target', 0
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose = out.pose
        m.scale.x = m.scale.y = m.scale.z = 0.05
        m.color.g, m.color.a = 1.0, 0.8
        self.pub_marker.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ArmMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
