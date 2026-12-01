"""Mission manager: turns "goto shelf_A" into stow -> undock -> Nav2 -> dock -> hand control.

Commands on /mission/command (std_msgs/String), e.g. from `ros2 run warehouse_nav mission`:
  goto <station> | <station>   drive there (stations come from stations.yaml)
  pick | place                 scripted arm routine at the current station (fallback)
  teleop | stow                hand control of the arm on / arm folded
  cancel                       stop everything
  list                         print the stations
Gestures on /operator/gesture ("fingers:N") are mapped through stations.yaml.

Publishes
  /mission/state     std_msgs/String  one-line status
  /mission/stations  visualization_msgs/MarkerArray  for RViz
  /arm/mode          std_msgs/String  stow | teleop
  /arm/auto_cmd      std_msgs/String  pick | place
  /cmd_vel_dock      geometry_msgs/Twist  undocking / docking moves
Uses the Nav2 action server /navigate_to_pose.
"""
import math
import os

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .control import dock_step, ranges_at, staging_pose


def default_stations_file():
    try:
        return os.path.join(get_package_share_directory('warehouse_nav'), 'config', 'stations.yaml')
    except Exception:  # noqa: BLE001
        return os.path.join(os.path.dirname(__file__), '..', 'config', 'stations.yaml')


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('stations_file', default_stations_file())
        self.declare_parameter('undock_distance', 0.45)
        self.declare_parameter('stow_time', 2.5)
        self.declare_parameter('nav_retries', 1)
        gp = lambda n: self.get_parameter(n).value
        with open(os.path.expanduser(gp('stations_file'))) as f:
            cfg = yaml.safe_load(f)
        self.stations = cfg['stations']
        self.dock_dist = float(cfg.get('dock_distance', 0.40))
        self.gestures = {int(k): str(v) for k, v in (cfg.get('gestures') or {}).items()}
        self.undock_dist = float(gp('undock_distance'))
        self.stow_time = float(gp('stow_time'))
        self.nav_retries = int(gp('nav_retries'))

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(String, 'mission/command', self._on_command, 10)
        self.create_subscription(String, 'operator/gesture', self._on_gesture, 10)
        self.create_subscription(String, 'sim/events', self._on_event, 10)
        self.create_subscription(String, 'sim/status', self._on_status, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.pub_state = self.create_publisher(String, 'mission/state', 10)
        self.pub_mode = self.create_publisher(String, 'arm/mode', 10)
        self.pub_auto = self.create_publisher(String, 'arm/auto_cmd', 10)
        self.pub_dock = self.create_publisher(Twist, 'cmd_vel_dock', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_markers = self.create_publisher(MarkerArray, 'mission/stations', latched)

        self.state = 'IDLE'
        self.docked_at = 'home'           # the robot starts parked at home
        self.goal = None                  # station name
        self.arm_mode = 'stow'
        self.sim_status = ''
        self.scan = None
        self.odom_xy = None
        self._t_state = self._now()
        self._undock_start = None
        self._goal_handle = None
        self._nav_future = None
        self._nav_tries = 0
        self._last_note = 'ready'

        self._publish_markers()
        self.create_timer(0.05, self._tick)
        self.create_timer(0.5, self._publish_state)
        self.create_timer(1.0, self._republish_mode)
        self.get_logger().info('Mission manager ready. Stations: %s' % ', '.join(self.stations))

    # ------------------------------------------------------------------ helpers
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _set(self, state, note=None):
        self.state = state
        self._t_state = self._now()
        if note:
            self._last_note = note
            self.get_logger().info('[%s] %s' % (state, note))

    def _arm(self, mode):
        self.arm_mode = mode
        self.pub_mode.publish(String(data=mode))

    def _republish_mode(self):
        # keeps the simulator in step if it was started after this node
        if self.state != 'ARM_AUTO' and self.arm_mode in ('stow', 'teleop'):
            self.pub_mode.publish(String(data=self.arm_mode))

    def _dock_cmd(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_dock.publish(t)

    def _publish_state(self):
        where = ('at %s' % self.docked_at) if self.docked_at else \
            ('-> %s' % self.goal if self.goal else 'between stations')
        hold = ''
        for part in self.sim_status.split():
            if part.startswith('holding=') and part != 'holding=none':
                hold = ' | ' + part.replace('=', ' ')
        self.pub_state.publish(String(data='%s %s | arm %s%s | %s'
                                      % (self.state, where, self.arm_mode, hold, self._last_note)))

    def _publish_markers(self):
        arr = MarkerArray()
        for i, (name, st) in enumerate(self.stations.items()):
            for kind in (Marker.ARROW, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns = 'stations'
                m.id = 2 * i + (kind == Marker.TEXT_VIEW_FACING)
                m.type, m.action = kind, Marker.ADD
                m.pose.position.x, m.pose.position.y = float(st['x']), float(st['y'])
                m.pose.orientation.z = math.sin(st['yaw'] / 2)
                m.pose.orientation.w = math.cos(st['yaw'] / 2)
                if kind == Marker.ARROW:
                    m.scale.x, m.scale.y, m.scale.z = 0.5, 0.08, 0.08
                    m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.5, 0.0, 0.9
                else:
                    m.pose.position.z = 0.6
                    m.scale.z = 0.3
                    m.text = name
                    m.color.r = m.color.g = m.color.b = m.color.a = 1.0
                arr.markers.append(m)
        self.pub_markers.publish(arr)

    # ------------------------------------------------------------------ inputs
    def _on_scan(self, msg):
        self.scan = msg

    def _on_odom(self, msg):
        self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_status(self, msg):
        self.sim_status = msg.data

    def _on_event(self, msg):
        ev = msg.data
        if ev.startswith('auto_done') or ev.startswith('auto_failed'):
            if self.state == 'ARM_AUTO':
                self._set('IDLE', ev.replace('_', ' ', 1))
                if self.docked_at and self.stations.get(self.docked_at, {}).get('teleop'):
                    self._arm('teleop')
                else:
                    self._arm('stow')
        elif ev.startswith(('grasped', 'released', 'landed', 'grasp_failed', 'release_blocked')):
            self._last_note = ev

    def _on_gesture(self, msg):
        try:
            n = int(msg.data.split(':')[1])
        except (IndexError, ValueError):
            return
        cmd = self.gestures.get(n)
        if cmd is None:
            self.get_logger().warn('no command mapped to %d fingers' % n)
            return
        if self.state != 'IDLE':
            self.get_logger().warn('gesture "%s" ignored: busy (%s)' % (cmd, self.state))
            return
        self.get_logger().info('gesture %d fingers -> %s' % (n, cmd))
        self._handle(cmd)

    def _on_command(self, msg):
        self._handle(msg.data)

    def _handle(self, text):
        words = text.strip().split()
        if not words:
            return
        cmd, arg = words[0].lower(), (words[1] if len(words) > 1 else None)
        if cmd in self.stations and arg is None and cmd not in ('pick', 'place', 'teleop', 'stow', 'cancel', 'list'):
            cmd, arg = 'goto', cmd
        if cmd == 'goto':
            if arg not in self.stations:
                self._last_note = 'unknown station %r' % arg
                self.get_logger().warn('%s; known: %s' % (self._last_note, ', '.join(self.stations)))
                return
            if self.state not in ('IDLE', 'FAILED'):
                self.get_logger().warn('busy (%s): send "cancel" first' % self.state)
                return
            if self.docked_at == arg:
                self._last_note = 'already at %s' % arg
                return
            self.goal = arg
            self._arm('stow')
            self._set('STOWING', 'going to %s: folding the arm' % arg)
        elif cmd in ('pick', 'place'):
            if self.state not in ('IDLE', 'FAILED'):
                self.get_logger().warn('busy (%s)' % self.state)
                return
            self.arm_mode = 'auto'
            self.pub_auto.publish(String(data=cmd))
            self._set('ARM_AUTO', 'scripted %s' % cmd)
        elif cmd in ('teleop', 'stow'):
            if self.state in ('IDLE', 'FAILED'):
                self._arm(cmd)
                self._last_note = 'arm %s' % cmd
        elif cmd in ('cancel', 'stop'):
            self._cancel()
        elif cmd == 'list':
            self.get_logger().info('stations: %s' % ', '.join(
                '%s (%.1f, %.1f)' % (n, s['x'], s['y']) for n, s in self.stations.items()))
        else:
            self.get_logger().warn('unknown command %r' % text)

    def _cancel(self):
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._goal_handle = None
        self._nav_future = None
        self._dock_cmd(0.0, 0.0)
        self.goal = None
        self._set('IDLE', 'cancelled')

    # ------------------------------------------------------------------ navigation
    def _send_nav_goal(self):
        st = self.stations[self.goal]
        x, y, yaw = staging_pose(st) if st.get('dock') else (st['x'], st['y'], st['yaw'])
        if not self.nav.wait_for_server(timeout_sec=0.5):
            self._set('FAILED', 'Nav2 is not running (no navigate_to_pose server)')
            return
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z = math.sin(yaw / 2)
        g.pose.pose.orientation.w = math.cos(yaw / 2)
        self._nav_future = self.nav.send_goal_async(g, feedback_callback=self._on_feedback)
        self._nav_future.add_done_callback(self._on_goal_response)
        self._set('NAVIGATING', 'planning path to %s (%.1f, %.1f)' % (self.goal, x, y))

    def _on_feedback(self, fb):
        d = fb.feedback.distance_remaining
        self._last_note = 'to %s: %.1f m left' % (self.goal, d)

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self._set('FAILED', 'Nav2 rejected the goal')
            return
        self._goal_handle = gh
        gh.get_result_async().add_done_callback(self._on_nav_result)

    def _on_nav_result(self, fut):
        if self.state != 'NAVIGATING':
            return
        status = fut.result().status
        self._goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            st = self.stations[self.goal]
            if st.get('dock'):
                self._set('DOCKING', 'arrived near %s, docking with the lidar' % self.goal)
            else:
                self._arrive()
        elif self._nav_tries < self.nav_retries:
            self._nav_tries += 1
            self._last_note = 'navigation failed (status %d), retrying' % status
            self._send_nav_goal()
        else:
            self._set('FAILED', 'navigation to %s failed (status %d)' % (self.goal, status))

    def _arrive(self):
        self._dock_cmd(0.0, 0.0)
        self.docked_at = self.goal
        st = self.stations[self.goal]
        self.goal = None
        if st.get('teleop'):
            self._arm('teleop')
        self._set('IDLE', 'arrived at %s%s' % (self.docked_at,
                                               ' - hand control on' if st.get('teleop') else ''))

    # ------------------------------------------------------------------ state machine
    def _tick(self):
        t = self._now() - self._t_state
        if self.state == 'STOWING':
            if t >= self.stow_time:
                if self.docked_at and self.stations.get(self.docked_at, {}).get('dock'):
                    self._undock_start = self.odom_xy
                    self._set('UNDOCKING', 'backing away from %s' % self.docked_at)
                else:
                    self.docked_at = None
                    self._nav_tries = 0
                    self._send_nav_goal()
        elif self.state == 'UNDOCKING':
            if self.odom_xy is None or self._undock_start is None:
                if t > 3.0:            # no odometry: time-based fallback
                    self._dock_cmd(0.0, 0.0)
                    self.docked_at = None
                    self._nav_tries = 0
                    self._send_nav_goal()
                else:
                    self._dock_cmd(-0.15, 0.0)
                return
            moved = math.hypot(self.odom_xy[0] - self._undock_start[0],
                               self.odom_xy[1] - self._undock_start[1])
            if moved >= self.undock_dist or t > 8.0:
                self._dock_cmd(0.0, 0.0)
                self.docked_at = None
                self._nav_tries = 0
                self._send_nav_goal()
            else:
                self._dock_cmd(-0.15, 0.0)
        elif self.state == 'ARM_AUTO':
            if t > 25.0:
                self._arm('stow')
                self._set('IDLE', 'arm routine timed out')
        elif self.state == 'DOCKING':
            s = self.scan
            if s is None:
                return
            front = ranges_at(s.ranges, s.angle_min, s.angle_increment, [0], 8)[0]
            left, right = ranges_at(s.ranges, s.angle_min, s.angle_increment, [10, -10])
            v, w, done = dock_step(front, left, right, self.dock_dist)
            if done or t > 20.0:
                if not done:
                    self._last_note = 'docking timed out at %.2f m' % front
                self._arrive()
            else:
                self._dock_cmd(v, w)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
