"""Drives a fixed tour through the aisles while slam_toolbox builds the map,
then saves the map with nav2_map_server's map_saver_cli.

The robot's pose comes from TF (map -> base_footprint), i.e. from SLAM itself.
You can take over at any time with the arrow keys in the PyBullet window
(teleop has priority over /cmd_vel), or run with autostart:=false and drive
the whole map yourself, then call:  ros2 run warehouse_nav save_map

Publishes /cmd_vel (geometry_msgs/Twist), /explorer/state (std_msgs/String)
"""
import math
import os
import subprocess

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .control import EXPLORE_ROUTE, go_to_point, ranges_at, turn_to


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def save_map(path, logger):
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', path,
           '--ros-args', '-p', 'save_map_timeout:=10.0']
    logger.info('saving map: %s' % ' '.join(cmd))
    try:
        r = subprocess.run(cmd, timeout=40, capture_output=True, text=True)
        ok = r.returncode == 0 and os.path.exists(path + '.yaml')
    except Exception as e:  # noqa: BLE001
        logger.error('map_saver failed: %s' % e)
        return False
    if ok:
        logger.info('map saved to %s.yaml / .pgm' % path)
    else:
        logger.error('map_saver failed:\n%s\n%s' % (r.stdout[-800:], r.stderr[-800:]))
    return ok


class MapExplorer(Node):
    def __init__(self):
        super().__init__('map_explorer')
        self.declare_parameter('autostart', True)
        self.declare_parameter('start_delay', 5.0)
        self.declare_parameter('save_path', '~/maps/warehouse_map')
        self.declare_parameter('auto_save', True)
        self.declare_parameter('max_speed', 0.35)
        gp = lambda n: self.get_parameter(n).value
        self.active = bool(gp('autostart'))
        self.save_path = gp('save_path')
        self.auto_save = bool(gp('auto_save'))
        self.v_max = float(gp('max_speed'))

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.scan = None
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_state = self.create_publisher(String, 'explorer/state', 10)
        self.wp = 0
        self.phase = 'wait'
        self.t0 = self.get_clock().now().nanoseconds * 1e-9 + float(gp('start_delay'))
        self.spin_target = None
        self.create_timer(0.05, self._tick)
        self.get_logger().info('Map explorer: %d waypoints, autostart=%s'
                               % (len(EXPLORE_ROUTE), self.active))

    def _on_scan(self, msg):
        self.scan = msg

    def _pose(self):
        for frame in ('map', 'odom'):
            try:
                t = self.tf.lookup_transform(frame, 'base_footprint', Time())
                tr = t.transform
                return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation)), frame
            except Exception:  # noqa: BLE001
                continue
        return None, None

    def _cmd(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.pub_state.publish(String(data='%s %d/%d' % (self.phase, self.wp, len(EXPLORE_ROUTE))))
        if not self.active or self.phase == 'done':
            return
        pose, frame = self._pose()
        if self.phase == 'wait':
            if now >= self.t0 and pose is not None and frame == 'map' and self.scan is not None:
                self.phase = 'spin'
                self.spin_target = pose[2] + 2 * math.pi
                self.spun = 0.0
                self.last_yaw = pose[2]
                self.get_logger().info('starting tour (first a full turn to seed the map)')
            return
        if pose is None:
            return
        if self.phase == 'spin':
            # one slow full turn so the first scans cover all directions
            d = math.atan2(math.sin(pose[2] - self.last_yaw), math.cos(pose[2] - self.last_yaw))
            self.spun += abs(d)
            self.last_yaw = pose[2]
            if self.spun >= 2 * math.pi:
                self.phase = 'tour'
            else:
                self._cmd(0.0, 0.5)
            return
        if self.phase == 'tour':
            s = self.scan
            front = min(ranges_at(s.ranges, s.angle_min, s.angle_increment, [0], 20)) if s else 9.0
            v, w, reached = go_to_point(pose, EXPLORE_ROUTE[self.wp], front, v_max=self.v_max)
            if reached:
                self.get_logger().info('waypoint %d/%d reached' % (self.wp + 1, len(EXPLORE_ROUTE)))
                self.wp += 1
                if self.wp >= len(EXPLORE_ROUTE):
                    self.phase = 'align'
                    self._cmd(0.0, 0.0)
                return
            self._cmd(v, w)
            return
        if self.phase == 'align':
            w, done = turn_to(pose[2], 0.0)
            if not done:
                self._cmd(0.0, w)
                return
            self._cmd(0.0, 0.0)
            self.phase = 'saving' if self.auto_save else 'done'
            self.get_logger().info('tour finished')
        if self.phase == 'saving':
            save_map(self.save_path, self.get_logger())
            self.phase = 'done'
            self.get_logger().info('Mapping done. Next: ros2 launch warehouse_bringup '
                                   'mission.launch.py map:=%s.yaml'
                                   % os.path.expanduser(self.save_path))


def main(args=None):
    rclpy.init(args=args)
    node = MapExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def save_map_main(args=None):
    """`ros2 run warehouse_nav save_map [path]` - save the current SLAM map."""
    import sys
    path = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('--') \
        else '~/maps/warehouse_map'
    rclpy.init(args=args)
    node = Node('save_map')
    save_map(path, node.get_logger())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
