"""PyBullet warehouse simulator as a ROS 2 node.

Publishes
  /scan               sensor_msgs/LaserScan   simulated 2D lidar, 10 Hz (frame laser_link)
  /odom               nav_msgs/Odometry       wheel odometry with drift, 30 Hz
  /tf                 odom -> base_footprint
  /tf_static          base_footprint -> base_link -> laser_link, panda_link0
  /joint_states       sensor_msgs/JointState  Panda joints
  /sim/ground_truth   geometry_msgs/PoseStamped  true robot pose (frame map = world)
  /sim/events         std_msgs/String  grasped / released / landed / auto_done ...
  /sim/status         std_msgs/String  "mode=stow holding=box_red bumped=0"
Subscribes
  /cmd_vel            geometry_msgs/Twist  from Nav2 (lowest priority)
  /cmd_vel_dock       geometry_msgs/Twist  from the mission manager (docking)
  /cmd_vel_teleop     geometry_msgs/Twist  manual driving (highest priority)
  /arm/target_pose    geometry_msgs/PoseStamped  teleop target in panda_link0
  /arm/gripper_cmd    std_msgs/Float32  operator gripper 1 open / 0 closed (teleop mode)
  /arm/mode           std_msgs/String   stow | teleop
  /arm/auto_cmd       std_msgs/String   pick | place  (scripted fallback routines)
PyBullet window keys: arrow keys drive the base, SPACE stops, F toggles the
follow camera.
"""
import math

import numpy as np
import pybullet as p
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from pybullet_utils import bullet_client
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from . import layout
from .lidar import Lidar2D
from .robot import (ARM_JOINT_NAMES, FINGER_JOINT_NAMES, LASER_HEIGHT, PANDA_MOUNT,
                    MobileManipulator)
from .world import build_world

PRIORITY = ('teleop', 'dock', 'nav')   # highest first


def _tf(parent, child, xyz, yaw, stamp):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    t.transform.rotation.z = math.sin(yaw / 2)
    t.transform.rotation.w = math.cos(yaw / 2)
    return t


class WarehouseSimNode(Node):
    def __init__(self):
        super().__init__('warehouse_sim')
        self.declare_parameter('gui', True)
        self.declare_parameter('rate', 60.0)
        self.declare_parameter('scan_rate', 10.0)
        self.declare_parameter('odom_noise', 0.02)        # relative velocity noise
        self.declare_parameter('odom_yaw_bias', 0.004)    # rad/s gyro-like drift
        self.declare_parameter('max_lin', 0.5)
        self.declare_parameter('max_ang', 1.5)
        self.declare_parameter('follow_camera', True)
        gp = lambda n: self.get_parameter(n).value
        self.gui = bool(gp('gui'))
        self.rate = float(gp('rate'))
        self.max_lin, self.max_ang = float(gp('max_lin')), float(gp('max_ang'))
        self.odom_noise = float(gp('odom_noise'))
        self.odom_bias = float(gp('odom_yaw_bias'))
        self.follow = bool(gp('follow_camera'))
        self.rng = np.random.default_rng(1)

        bc = bullet_client.BulletClient(connection_mode=p.GUI if self.gui else p.DIRECT)
        self.bc = bc
        bc.setGravity(0, 0, -9.81)
        bc.setTimeStep(1.0 / (self.rate * 4))
        if self.gui:
            bc.configureDebugVisualizer(bc.COV_ENABLE_GUI, 0)
            bc.configureDebugVisualizer(bc.COV_ENABLE_SHADOWS, 1)
        statics, surfaces, objects = build_world(bc)
        self.robot = MobileManipulator(bc, layout.SPAWN, objects, surfaces,
                                       list(statics.values()))
        self.lidar = Lidar2D(bc)
        self.cam_dist, self.cam_pitch = 3.2, -35.0
        self._status_text = None

        # odometry estimate (starts at the spawn pose, = odom frame origin)
        self.ox = self.oy = self.oyaw = 0.0
        self.cmd = {k: (Twist(), -1e9) for k in PRIORITY}
        self.v_out = self.w_out = 0.0
        self.tick = 0
        self._op_closed = None

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_scan = self.create_publisher(LaserScan, 'scan', qos)
        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.pub_js = self.create_publisher(JointState, 'joint_states', 10)
        self.pub_gt = self.create_publisher(PoseStamped, 'sim/ground_truth', 10)
        self.pub_ev = self.create_publisher(String, 'sim/events', 10)
        self.pub_status = self.create_publisher(String, 'sim/status', 10)
        self.tfb = TransformBroadcaster(self)
        self.stfb = StaticTransformBroadcaster(self)

        self.create_subscription(Twist, 'cmd_vel', lambda m: self._on_cmd('nav', m), 10)
        self.create_subscription(Twist, 'cmd_vel_dock', lambda m: self._on_cmd('dock', m), 10)
        self.create_subscription(Twist, 'cmd_vel_teleop', lambda m: self._on_cmd('teleop', m), 10)
        self.create_subscription(PoseStamped, 'arm/target_pose', self._on_target, 10)
        self.create_subscription(Float32, 'arm/gripper_cmd', self._on_gripper, 10)
        self.create_subscription(String, 'arm/mode', self._on_mode, 10)
        self.create_subscription(String, 'arm/auto_cmd', self._on_auto, 10)

        now = self.get_clock().now().to_msg()
        self.stfb.sendTransform([
            _tf('base_footprint', 'base_link', (0.0, 0.0, 0.0), 0.0, now),
            _tf('base_link', 'laser_link', (0.0, 0.0, LASER_HEIGHT), 0.0, now),
            _tf('base_link', 'panda_link0', PANDA_MOUNT, 0.0, now),
        ])
        self.create_timer(1.0 / self.rate, self._step)
        self.get_logger().info(
            'Warehouse ready. Robot at spawn %s. In the PyBullet window: arrow keys '
            'drive, SPACE stops, F toggles the follow camera.' % (layout.SPAWN,))

    # ---------------------------------------------------------------- inputs
    def _on_cmd(self, src, msg):
        self.cmd[src] = (msg, self._now())

    def _on_target(self, msg):
        q = msg.pose.position
        self.robot.set_target([q.x, q.y, q.z])

    def _on_gripper(self, msg):
        # Edge-triggered: only a change of the operator's hand (open -> closed or
        # closed -> open) acts. Entering teleop with a relaxed open hand therefore
        # does not drop a box the robot is carrying.
        closed = msg.data < 0.5
        if self._op_closed is not None and closed != self._op_closed:
            self.robot.set_gripper(msg.data)
        self._op_closed = closed

    def _on_mode(self, msg):
        mode = msg.data.strip().lower()
        if mode in ('stow', 'teleop'):
            if mode != self.robot.mode:
                self.get_logger().info('arm mode -> %s' % mode)
            self.robot.set_mode(mode)
        else:
            self.get_logger().warn('unknown arm mode %r (stow|teleop)' % msg.data)

    def _on_auto(self, msg):
        kind = msg.data.strip().lower()
        self.get_logger().info('scripted %s requested' % kind)
        self.robot.start_routine(kind)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _keyboard(self):
        if not self.gui:
            return
        keys = self.bc.getKeyboardEvents()
        v = w = 0.0
        down = lambda k: k in keys and keys[k] & p.KEY_IS_DOWN
        if down(p.B3G_UP_ARROW):
            v += 0.4
        if down(p.B3G_DOWN_ARROW):
            v -= 0.25
        if down(p.B3G_LEFT_ARROW):
            w += 1.0
        if down(p.B3G_RIGHT_ARROW):
            w -= 1.0
        if v or w:
            t = Twist()
            t.linear.x, t.angular.z = v, w
            self.cmd['teleop'] = (t, self._now())
        if ord(' ') in keys and keys[ord(' ')] & p.KEY_WAS_TRIGGERED:
            self.cmd['teleop'] = (Twist(), self._now())
        if ord('f') in keys and keys[ord('f')] & p.KEY_WAS_TRIGGERED:
            self.follow = not self.follow

    def _select_cmd(self):
        now = self._now()
        for src in PRIORITY:
            msg, t = self.cmd[src]
            if now - t < 0.5:
                return msg.linear.x, msg.angular.z
        return 0.0, 0.0

    # ---------------------------------------------------------------- loop
    def _step(self):
        dt = 1.0 / self.rate
        self._keyboard()
        v, w = self._select_cmd()
        v = float(np.clip(v, -self.max_lin, self.max_lin))
        w = float(np.clip(w, -self.max_ang, self.max_ang))
        # acceleration limits
        self.v_out += float(np.clip(v - self.v_out, -1.0 * dt, 1.0 * dt))
        self.w_out += float(np.clip(w - self.w_out, -4.0 * dt, 4.0 * dt))
        self.robot.set_cmd(self.v_out, self.w_out)
        self.robot.step(dt, substeps=4)
        if self.robot.bumped:
            self.v_out = self.w_out = 0.0

        # wheel odometry: what the robot actually did, plus noise and drift
        va, wa = self.robot.v, self.robot.w
        vm = va * (1 + self.rng.normal(0, self.odom_noise))
        wm = wa * (1 + self.rng.normal(0, self.odom_noise)) + \
            (self.odom_bias if abs(va) + abs(wa) > 1e-3 else 0.0)
        mid = self.oyaw + 0.5 * wm * dt
        self.ox += vm * math.cos(mid) * dt
        self.oy += vm * math.sin(mid) * dt
        self.oyaw = math.atan2(math.sin(self.oyaw + wm * dt), math.cos(self.oyaw + wm * dt))

        self.tick += 1
        stamp = self.get_clock().now().to_msg()
        if self.tick % 2 == 0:
            self._publish_odom(stamp, vm, wm)
            self._publish_joints(stamp)
        if self.tick % max(1, int(self.rate / 10.0)) == 0:
            self._publish_scan(stamp)
            self._publish_gt(stamp)
        if self.tick % int(self.rate / 2) == 0:
            self._publish_status()
        for ev in self.robot.events:
            self.get_logger().info('event: %s' % ev)
            self.pub_ev.publish(String(data=ev))
        self.robot.events.clear()
        if self.gui and self.follow:
            self.bc.resetDebugVisualizerCamera(
                self.cam_dist, math.degrees(self.robot.yaw) - 90.0, self.cam_pitch,
                [self.robot.x, self.robot.y, 0.4])

    def _publish_odom(self, stamp, vm, wm):
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
        o.pose.pose.orientation.z = math.sin(self.oyaw / 2)
        o.pose.pose.orientation.w = math.cos(self.oyaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = vm, wm
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.01
        cov[35] = 0.02
        o.pose.covariance = cov
        o.twist.covariance = cov
        self.pub_odom.publish(o)
        self.tfb.sendTransform(_tf('odom', 'base_footprint', (self.ox, self.oy, 0.0),
                                   self.oyaw, stamp))

    def _publish_joints(self, stamp):
        js = JointState()
        js.header.stamp = stamp
        js.name = ARM_JOINT_NAMES + FINGER_JOINT_NAMES
        js.position = [float(q) for q in self.robot.joint_positions()]
        self.pub_js.publish(js)

    def _publish_scan(self, stamp):
        r = self.robot
        ranges = self.lidar.scan(r.x, r.y, r.yaw)
        s = LaserScan()
        s.header.stamp = stamp
        s.header.frame_id = 'laser_link'
        s.angle_min = float(self.lidar.angle_min)
        s.angle_increment = float(self.lidar.angle_increment)
        s.angle_max = float(self.lidar.angle_min + self.lidar.angle_increment * (self.lidar.n - 1))
        s.time_increment = 0.0
        s.scan_time = 0.1
        s.range_min = float(self.lidar.start)
        s.range_max = float(self.lidar.range_max)
        s.ranges = [float(x) for x in ranges]
        self.pub_scan.publish(s)

    def _publish_gt(self, stamp):
        r = self.robot
        m = PoseStamped()
        m.header.stamp = stamp
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y = r.x, r.y
        m.pose.orientation.z = math.sin(r.yaw / 2)
        m.pose.orientation.w = math.cos(r.yaw / 2)
        self.pub_gt.publish(m)

    def _publish_status(self):
        r = self.robot
        txt = 'mode=%s holding=%s bumped=%d' % (r.mode, r.holding() or 'none', int(r.bumped))
        self.pub_status.publish(String(data=txt))
        if self.gui:
            kw = {'replaceItemUniqueId': self._status_text} if self._status_text is not None else {}
            self._status_text = self.bc.addUserDebugText(
                'arm: %s | holding: %s' % (r.mode, r.holding() or '-'),
                [r.x, r.y, 1.45], textColorRGB=[0.1, 0.1, 0.1], textSize=1.3, **kw)

    def destroy_node(self):
        try:
            self.bc.disconnect()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WarehouseSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
