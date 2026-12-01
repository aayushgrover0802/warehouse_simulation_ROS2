"""MediaPipe Pose + Hands on /image_raw.

Pose (as before): shoulder/elbow/wrist of the tracked arm -> robot arm target.
Hands (new):
  * tracked arm's hand: open hand = gripper open, fist = gripper closed
  * other hand, raised above the shoulder: hold N fingers for `hold_time`
    seconds to send a command (the mission manager maps N to an action)

Publishes
  /human_arm/keypoints   geometry_msgs/PoseArray  [shoulder, elbow, wrist] (metres)
  /arm/gripper_cmd       std_msgs/Float32  1.0 open, 0.0 closed (every frame a hand is seen)
  /operator/gesture      std_msgs/String   "fingers:N" when a command gesture fires
  /pose/latency_ms       std_msgs/Float32
  /pose/debug_image      sensor_msgs/Image  the annotated preview
Subscribes
  /image_raw, /mission/state (shown on the preview)
"""
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from .gestures import CommandGesture, GripperGesture, assign_hands, count_fingers
from .mapping import elbow_angle_deg
from .overlay import draw_overlay

# MediaPipe Pose landmark indices: (shoulder, elbow, wrist)
ARM_IDX = {'right': (12, 14, 16), 'left': (11, 13, 15)}
OTHER = {'right': 'left', 'left': 'right'}
GREEN, ORANGE, CYAN, WHITE, MAGENTA = (0, 220, 0), (0, 165, 255), (255, 220, 0), (255, 255, 255), (255, 0, 255)


class PoseEstimatorNode(Node):
    def __init__(self):
        super().__init__('pose_estimator_node')
        self.declare_parameter('arm', 'right')            # which of YOUR arms drives the robot
        self.declare_parameter('model_complexity', 1)     # 0 fast, 1 default, 2 heavy
        self.declare_parameter('min_visibility', 0.5)
        self.declare_parameter('show_window', True)
        self.declare_parameter('enable_hands', True)
        self.declare_parameter('gesture_commands', True)
        self.declare_parameter('hold_time', 2.0)

        arm = self.get_parameter('arm').value
        if arm not in ARM_IDX:
            self.get_logger().warn("arm must be 'right' or 'left', using 'right'")
            arm = 'right'
        self.arm = arm
        self.idx = ARM_IDX[arm]
        self.other_idx = ARM_IDX[OTHER[arm]]
        self.min_vis = float(self.get_parameter('min_visibility').value)
        self.show = bool(self.get_parameter('show_window').value)
        self.use_hands = bool(self.get_parameter('enable_hands').value)
        self.use_cmds = bool(self.get_parameter('gesture_commands').value)

        self.mp_pose = mp.solutions.pose
        self.pose = self.mp_pose.Pose(
            model_complexity=int(self.get_parameter('model_complexity').value),
            smooth_landmarks=True, min_detection_confidence=0.5, min_tracking_confidence=0.5)
        self.hands = None
        if self.use_hands:
            self.hands = mp.solutions.hands.Hands(
                max_num_hands=2, model_complexity=0,
                min_detection_confidence=0.5, min_tracking_confidence=0.5)
        self.grip = GripperGesture(frames=3)
        self.cmd = CommandGesture(hold_s=float(self.get_parameter('hold_time').value))

        self.sub = self.create_subscription(Image, 'image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, 'mission/state', self._on_state, 10)
        self.pub_kp = self.create_publisher(PoseArray, 'human_arm/keypoints', 10)
        self.pub_grip = self.create_publisher(Float32, 'arm/gripper_cmd', 10)
        self.pub_gest = self.create_publisher(String, 'operator/gesture', 10)
        self.pub_lat = self.create_publisher(Float32, 'pose/latency_ms', 10)
        self.pub_dbg = self.create_publisher(Image, 'pose/debug_image', qos_profile_sensor_data)

        self.mission_state = ''
        self._fps = 0.0
        self._last = time.monotonic()
        self._warned_enc = False
        self._last_fired = ('', 0.0)
        self.get_logger().info('Tracking your %s arm; hands %s' %
                               (arm, 'on' if self.use_hands else 'off'))

    def _on_state(self, msg):
        self.mission_state = msg.data

    # ------------------------------------------------------------------ hands
    def _process_hands(self, rgb, img_lm, t):
        """Returns overlay data: (hand point lists, status lines)."""
        res = self.hands.process(rgb)
        draw, lines = [], []
        if not res.multi_hand_landmarks:
            state = self.grip.update(None)
        else:
            wrists = [(h.landmark[0].x, h.landmark[0].y) for h in res.multi_hand_landmarks]
            own = other = None
            raised = False
            if img_lm is not None:
                lw, ls = img_lm.landmark[self.other_idx[2]], img_lm.landmark[self.other_idx[0]]
                own = (img_lm.landmark[self.idx[2]].x, img_lm.landmark[self.idx[2]].y)
                other = (lw.x, lw.y)
                raised = lw.visibility > 0.3 and lw.y < ls.y      # image y grows downward
            g, c = assign_hands(wrists, own, other)
            # With no body found, assume a single visible hand is the gripper hand.
            if img_lm is None and len(wrists) == 1:
                g = 0
            world = res.multi_hand_world_landmarks
            grip_lm = None
            if g is not None:
                grip_lm = [(p.x, p.y, p.z) for p in world[g].landmark]
            state = self.grip.update(grip_lm)
            for i, h in enumerate(res.multi_hand_landmarks):
                col = GREEN if i == g else (MAGENTA if i == c else WHITE)
                draw.append(([(p.x, p.y) for p in h.landmark], col))

            if self.use_cmds and c is not None:
                n = count_fingers([(p.x, p.y, p.z) for p in world[c].landmark])
                fired, prog = self.cmd.update(n, raised, t)
                if fired is not None:
                    self.pub_gest.publish(String(data='fingers:%d' % fired))
                    self.get_logger().info('gesture command: %d fingers' % fired)
                    self._last_fired = ('sent: %d fingers' % fired, t)
                if prog > 0:
                    lines.append(('command: %d fingers  %3.0f%%' % (n, prog * 100), MAGENTA))
                elif not raised:
                    lines.append(('raise other hand above shoulder to command', WHITE))
            else:
                self.cmd.update(None, False, t)
        if state is not None:
            self.pub_grip.publish(Float32(data=1.0 if state == 'open' else 0.0))
            lines.insert(0, ('gripper hand: %s' % state.upper(), GREEN if state == 'open' else ORANGE))
        else:
            lines.insert(0, ('gripper hand: not seen', WHITE))
        if self._last_fired[0] and t - self._last_fired[1] < 3.0:
            lines.append((self._last_fired[0], CYAN))
        return draw, lines

    # ------------------------------------------------------------------ main
    def on_image(self, msg):
        if msg.encoding not in ('bgr8', 'rgb8'):
            if not self._warned_enc:
                self.get_logger().error('Unsupported encoding %s' % msg.encoding)
                self._warned_enc = True
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        rgb = frame if msg.encoding == 'rgb8' else cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        t = time.monotonic()

        results = self.pose.process(rgb)
        angle = float('nan')
        world, img_lm = results.pose_world_landmarks, results.pose_landmarks
        if world is not None and img_lm is not None:
            vis = [img_lm.landmark[i].visibility for i in self.idx]
            if min(vis) >= self.min_vis:
                pts = [(world.landmark[i].x, world.landmark[i].y, world.landmark[i].z)
                       for i in self.idx]
                out = PoseArray()
                out.header = msg.header
                for x, y, z in pts:
                    pose = Pose()
                    pose.position.x, pose.position.y, pose.position.z = x, y, z
                    pose.orientation.w = 1.0
                    out.poses.append(pose)
                self.pub_kp.publish(out)
                angle = elbow_angle_deg(*pts)

        hand_draw, lines = [], []
        if self.hands is not None:
            hand_draw, lines = self._process_hands(rgb, img_lm, t)
        if self.mission_state:
            lines.insert(0, ('robot: %s' % self.mission_state[:60], CYAN))

        lat = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e6
        self.pub_lat.publish(Float32(data=float(lat)))
        now = time.monotonic()
        inst = 1.0 / max(now - self._last, 1e-6)
        self._last = now
        self._fps = inst if self._fps == 0.0 else 0.9 * self._fps + 0.1 * inst

        want_topic = self.pub_dbg.get_subscription_count() > 0
        if self.show or want_topic:
            bgr = frame if msg.encoding == 'bgr8' else cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            vis = draw_overlay(
                bgr, img_lm.landmark if img_lm is not None else None, self.idx,
                self.arm, self.min_vis, angle, self._fps, lat,
                connections=self.mp_pose.POSE_CONNECTIONS, hands=hand_draw, extra=lines)
            if want_topic:
                out = Image()
                out.header = msg.header
                out.height, out.width = vis.shape[:2]
                out.encoding, out.is_bigendian, out.step = 'bgr8', 0, out.width * 3
                out.data = vis.tobytes()
                self.pub_dbg.publish(out)
            if self.show:
                self.show_window(vis)

    def show_window(self, vis):
        try:
            cv2.imshow('pose_estimator', vis)
            cv2.waitKey(1)
        except cv2.error as e:
            self.show = False
            self.get_logger().error(
                'Cannot open the OpenCV window (%s). Showing it as a ROS topic '
                'instead: run  ros2 run rqt_image_view rqt_image_view  and pick '
                '/pose/debug_image' % str(e).strip().splitlines()[-1])

    def destroy_node(self):
        self.pose.close()
        if self.hands is not None:
            self.hands.close()
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PoseEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
