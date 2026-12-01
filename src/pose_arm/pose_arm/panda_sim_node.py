"""PyBullet Panda wrapped as a ROS 2 node.

Subscribes  /arm/target_pose  geometry_msgs/PoseStamped  (position used, panda_link0)
            /arm/gripper_cmd  std_msgs/Float32           (1.0 open ... 0.0 closed)
Publishes   /joint_states     sensor_msgs/JointState
            /arm/ee_pose      geometry_msgs/PoseStamped  (where the gripper really is)
Test without any vision:
  ros2 topic pub -r 10 /arm/target_pose geometry_msgs/PoseStamped \
    "{header: {frame_id: panda_link0}, pose: {position: {x: 0.5, y: 0.1, z: 0.3}}}"
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32

from .panda_arm import JOINT_NAMES, PandaArm


class PandaSimNode(Node):
    def __init__(self):
        super().__init__('panda_sim_node')
        self.declare_parameter('gui', True)
        self.declare_parameter('rate_hz', 60.0)

        rate = float(self.get_parameter('rate_hz').value)
        self.arm = PandaArm(gui=bool(self.get_parameter('gui').value),
                            time_step=1.0 / 240.0)
        # 240 Hz physics: substeps per tick so sim time tracks wall time.
        self.substeps = max(1, round(240.0 / rate))

        self.create_subscription(PoseStamped, 'arm/target_pose', self.on_target, 10)
        self.create_subscription(Float32, 'arm/gripper_cmd', self.on_gripper, 10)
        self.pub_js = self.create_publisher(JointState, 'joint_states', 10)
        self.pub_ee = self.create_publisher(PoseStamped, 'arm/ee_pose', 10)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info('Panda ready (PyBullet). Waiting for /arm/target_pose')

    def on_target(self, msg):
        p = msg.pose.position
        self.arm.set_target([p.x, p.y, p.z])

    def on_gripper(self, msg):
        self.arm.set_gripper(msg.data)

    def tick(self):
        self.arm.step(self.substeps)
        now = self.get_clock().now().to_msg()

        js = JointState()
        js.header.stamp = now
        js.name = list(JOINT_NAMES)
        js.position = [float(q) for q in self.arm.joint_positions()]
        self.pub_js.publish(js)

        ee = PoseStamped()
        ee.header.stamp = now
        ee.header.frame_id = 'panda_link0'
        x, y, z = self.arm.ee_position()
        ee.pose.position.x, ee.pose.position.y, ee.pose.position.z = x, y, z
        ee.pose.orientation.x = 1.0
        self.pub_ee.publish(ee)

    def destroy_node(self):
        self.arm.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PandaSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
