"""Mobile manipulator in PyBullet: differential-drive base + Franka Panda. No ROS.

The base is a TurtleBot-style round differential-drive platform, scaled up
(radius 0.28 m) so it can carry a Panda; a real TurtleBot 3 is far too small
for a 18 kg arm. The base is moved kinematically from (v, w) commands, which is
how most navigation simulators treat a diff-drive base; the arm, the gripper
and the objects are simulated with physics.

Grasping uses a "grasp assist": when the gripper closes with an object between
the fingers, the object is fixed to the hand with a constraint. Friction-only
grasping in PyBullet is fragile and would make the demo unreliable.
"""
import math
import os
import tempfile

import numpy as np
import pybullet as p
import pybullet_data

BASE_RADIUS = 0.28
BASE_TOP = 0.27                     # height of the plate the Panda stands on
PANDA_MOUNT = (0.08, 0.0, BASE_TOP)  # panda_link0 in base_link
LASER_HEIGHT = 0.20                 # simulated 2D lidar ring, base centre

ARM_JOINT_NAMES = ['panda_joint%d' % i for i in range(1, 8)]
FINGER_JOINT_NAMES = ['panda_finger_joint1', 'panda_finger_joint2']
FINGER_OPEN = 0.04
REST_POSE = [0.0, -0.5, 0.0, -2.2, 0.0, 1.7, 0.785]
CARRY_POSE = [0.0, -1.1, 0.0, -2.6, 0.0, 1.55, 0.785]   # folded over the base
READY_TARGET = (0.42, 0.0, 0.45)   # panda_link0 frame: above the work surface


def _panda_body_xml():
    """The Panda URDF links/joints with absolute mesh paths."""
    d = os.path.join(pybullet_data.getDataPath(), 'franka_panda')
    with open(os.path.join(d, 'panda.urdf')) as f:
        txt = f.read()
    txt = txt.replace('package://meshes/', d + '/meshes/')
    start = txt.index('>', txt.index('<robot')) + 1
    return txt[start:txt.rindex('</robot>')]


def build_urdf():
    """Write the combined base + Panda URDF to a temp file and return its path."""
    mx, my, mz = PANDA_MOUNT
    r = BASE_RADIUS

    def cyl(name, rad, length, xyz, rpy, rgba):
        return f'''
  <link name="{name}">
    <inertial><mass value="0.5"/><inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0" rpy="{rpy}"/><geometry><cylinder radius="{rad}" length="{length}"/></geometry>
      <material name="{name}_m"><color rgba="{rgba}"/></material></visual>
  </link>
  <joint name="{name}_joint" type="fixed"><parent link="base_link"/><child link="{name}"/>
    <origin xyz="{xyz}" rpy="0 0 0"/></joint>'''

    base = f'''<?xml version="1.0"?>
<robot name="mobile_panda">
  <link name="base_link">
    <!-- inertial origin at the link origin: PyBullet places a body by its
         inertial frame, so an offset here would sink the whole robot -->
    <inertial><origin xyz="0 0 0"/><mass value="25"/>
      <inertia ixx="0.5" iyy="0.5" izz="0.8" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0.155"/><geometry><cylinder radius="{r}" length="0.23"/></geometry>
      <material name="chassis"><color rgba="0.18 0.18 0.2 1"/></material></visual>
    <collision><origin xyz="0 0 0.155"/><geometry><cylinder radius="{r}" length="0.23"/></geometry></collision>
  </link>
  {cyl('top_plate', r - 0.005, 0.012, f'0 0 {BASE_TOP - 0.006}', '0 0 0', '0.85 0.85 0.88 1')}
  {cyl('lidar_ring', r + 0.004, 0.03, f'0 0 {LASER_HEIGHT}', '0 0 0', '0.1 0.6 0.9 1')}
  {cyl('wheel_left', 0.05, 0.04, f'0 {r - 0.03} 0.05', '1.5708 0 0', '0.05 0.05 0.05 1')}
  {cyl('wheel_right', 0.05, 0.04, f'0 {-(r - 0.03)} 0.05', '1.5708 0 0', '0.05 0.05 0.05 1')}
  <joint name="base_to_panda" type="fixed"><parent link="base_link"/><child link="panda_link0"/>
    <origin xyz="{mx} {my} {mz}" rpy="0 0 0"/></joint>
'''
    xml = base + _panda_body_xml() + '\n</robot>\n'
    fd, path = tempfile.mkstemp(prefix='mobile_panda_', suffix='.urdf')
    with os.fdopen(fd, 'w') as f:
        f.write(xml)
    return path


def yaw_quat(yaw):
    return [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]


class MobileManipulator:
    def __init__(self, bc, pose=(0.0, 0.0, 0.0), objects=None, surfaces=None,
                 obstacles=None, max_joint_vel=2.0):
        self.bc = bc
        self.x, self.y, self.yaw = pose
        self.urdf = build_urdf()
        self.id = bc.loadURDF(self.urdf, [self.x, self.y, 0], yaw_quat(self.yaw),
                              useFixedBase=True)
        self.objects = dict(objects or {})        # name -> body id
        self.surfaces = dict(surfaces or {})      # body id -> name
        self.obstacles = list(obstacles or [])    # static body ids
        self.max_joint_vel = max_joint_vel

        names = {}
        for j in range(bc.getNumJoints(self.id)):
            info = bc.getJointInfo(self.id, j)
            names[info[1].decode()] = j
        self.arm_joints = [names[n] for n in ARM_JOINT_NAMES]
        self.finger_joints = [names[n] for n in FINGER_JOINT_NAMES]
        self.ee_link = names['panda_grasptarget_hand']
        self.link0 = names['base_to_panda']
        movable = [j for j in range(bc.getNumJoints(self.id))
                   if bc.getJointInfo(self.id, j)[2] != p.JOINT_FIXED]
        self._movable = movable
        infos = [bc.getJointInfo(self.id, j) for j in movable]
        self._lower = [i[8] for i in infos]
        self._upper = [i[9] for i in infos]
        self._range = [u - l for l, u in zip(self._lower, self._upper)]
        self._rest = REST_POSE + [FINGER_OPEN, FINGER_OPEN]
        self._down = bc.getQuaternionFromEuler([math.pi, 0.0, 0.0])

        for j, q in zip(self.arm_joints, CARRY_POSE):
            bc.resetJointState(self.id, j, q)
        for j in self.finger_joints:
            bc.resetJointState(self.id, j, FINGER_OPEN)

        self.v = 0.0
        self.w = 0.0
        self.bumped = False
        self.mode = 'stow'                       # stow | teleop | auto
        self._requested = 'stow'                 # last mode asked for from outside
        self.target_local = np.array([0.45, 0.0, 0.40])
        self.opening = 1.0                       # commanded gripper, 1 open 0 closed
        self.held = None                         # (name, constraint id)
        self.events = []                         # strings for the ROS node
        self._routine = None
        self._auto_target = None
        self._auto_open = 1.0
        self._pending_land = []                  # (name, time to check)
        self.t = 0.0

    # ------------------------------------------------------------------ base
    def set_cmd(self, v, w):
        self.v, self.w = float(v), float(w)

    def _collides(self):
        for b in self.obstacles:
            if self.bc.getClosestPoints(self.id, b, 0.005, linkIndexA=-1):
                return True
        return False

    def _move_base(self, dt):
        if abs(self.v) < 1e-6 and abs(self.w) < 1e-6:
            return
        old = (self.x, self.y, self.yaw)
        yaw = self.yaw + self.w * dt
        mid = self.yaw + 0.5 * self.w * dt
        x = self.x + self.v * math.cos(mid) * dt
        y = self.y + self.v * math.sin(mid) * dt
        self._place_base(x, y, yaw)
        if self._collides():
            self._place_base(*old)
            self.bumped = True
            self.v = self.w = 0.0
        else:
            self.bumped = False

    def _place_base(self, x, y, yaw):
        self.x, self.y = x, y
        self.yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        self.bc.resetBasePositionAndOrientation(self.id, [x, y, 0], yaw_quat(self.yaw))
        if self.held is not None:
            # carry the held box with the hand exactly (the constraint alone
            # lags behind when the base jumps)
            name, cid, rpos, rorn = self.held
            ls = self.bc.getLinkState(self.id, self.ee_link, computeForwardKinematics=True)
            pos, orn = self.bc.multiplyTransforms(ls[4], ls[5], rpos, rorn)
            bid = self.objects[name]
            self.bc.resetBasePositionAndOrientation(bid, pos, orn)
            self.bc.resetBaseVelocity(bid, [0, 0, 0], [0, 0, 0])

    # ------------------------------------------------------------------ arm
    def set_mode(self, mode):
        """stow or teleop. Repeated requests for the same mode are ignored."""
        if mode not in ('stow', 'teleop') or mode == self._requested:
            return
        self._requested = mode
        if mode == 'teleop':
            self._routine = None
            self.target_local = np.array(READY_TARGET)   # until the operator's target arrives
            self.mode = 'teleop'
        elif self.mode == 'teleop':
            # lift straight up first so an open gripper does not drag a box along
            self._routine = self._lift_and_stow()
            self.mode = 'auto'
        else:
            self._routine = None
            self.mode = 'stow'

    def _lift_and_stow(self):
        cur = self.to_local(self.ee_world())
        self._auto_target = cur.copy()
        yield from self._goto([cur[0], cur[1], max(cur[2] + 0.15, 0.40)], timeout=1.5, tol=0.02)
        self.mode = 'stow'

    def set_target(self, xyz_local):
        self.target_local = np.asarray(xyz_local, float)

    def set_gripper(self, opening):
        """Operator gripper command (used in teleop mode)."""
        if self.mode != 'teleop':
            return
        if opening >= 0.5 and self.held is not None and self.ee_error(self.target_local) > 0.05:
            # Arm is still swinging out of the carry pose: dropping now would
            # throw the box on the floor.
            self.events.append('release_blocked arm still moving - hold it in place, '
                               'then close and open your hand again')
            return
        self._apply_gripper(float(np.clip(opening, 0.0, 1.0)))

    def _apply_gripper(self, opening):
        was_closed = self.opening < 0.5
        self.opening = opening
        if opening < 0.5 and not was_closed and self.held is None:
            self._try_grasp()
        elif opening >= 0.5 and was_closed and self.held is not None:
            self._release()

    def link0_pose(self):
        s = self.bc.getLinkState(self.id, self.link0, computeForwardKinematics=True)
        return s[4], s[5]

    def to_world(self, local):
        pos, orn = self.link0_pose()
        return np.array(self.bc.multiplyTransforms(pos, orn, list(local), [0, 0, 0, 1])[0])

    def to_local(self, world):
        pos, orn = self.link0_pose()
        ipos, iorn = self.bc.invertTransform(pos, orn)
        return np.array(self.bc.multiplyTransforms(ipos, iorn, list(world), [0, 0, 0, 1])[0])

    def ee_world(self):
        return np.array(self.bc.getLinkState(self.id, self.ee_link,
                                             computeForwardKinematics=True)[4])

    def ee_error(self, target_local):
        return float(np.linalg.norm(self.ee_world() - self.to_world(target_local)))

    def _drive_arm(self):
        bc = self.bc
        if self.mode == 'stow':
            q = CARRY_POSE
        else:
            tgt = self._auto_target if self.mode == 'auto' and self._auto_target is not None \
                else self.target_local
            pos, orn = self.link0_pose()
            world = bc.multiplyTransforms(pos, orn, list(tgt), [0, 0, 0, 1])[0]
            world_orn = bc.multiplyTransforms([0, 0, 0], orn, [0, 0, 0], self._down)[1]
            sol = bc.calculateInverseKinematics(
                self.id, self.ee_link, world, world_orn,
                lowerLimits=self._lower, upperLimits=self._upper,
                jointRanges=self._range, restPoses=self._rest,
                maxNumIterations=60, residualThreshold=1e-4)
            q = sol[:7]
        for j, qi in zip(self.arm_joints, q):
            bc.setJointMotorControl2(self.id, j, p.POSITION_CONTROL, targetPosition=qi,
                                     force=240.0, maxVelocity=self.max_joint_vel)
        finger = FINGER_OPEN * self.opening
        if self.held is not None:
            finger = max(finger, 0.5 * 0.05 - 0.002)   # rest on the cube faces
        for j in self.finger_joints:
            bc.setJointMotorControl2(self.id, j, p.POSITION_CONTROL,
                                     targetPosition=finger, force=40.0)

    # ------------------------------------------------------------------ grasp
    def _try_grasp(self, radius=0.06):
        ee = self.ee_world()
        best, best_d = None, radius
        for name, bid in self.objects.items():
            d = np.linalg.norm(np.array(self.bc.getBasePositionAndOrientation(bid)[0]) - ee)
            if d < best_d:
                best, best_d = name, d
        if best is None:
            self.events.append('grasp_failed nothing between the fingers')
            return False
        bid = self.objects[best]
        ls = self.bc.getLinkState(self.id, self.ee_link, computeForwardKinematics=True)
        opos, oorn = self.bc.getBasePositionAndOrientation(bid)
        ipos, iorn = self.bc.invertTransform(ls[4], ls[5])
        rpos, rorn = self.bc.multiplyTransforms(ipos, iorn, opos, oorn)
        cid = self.bc.createConstraint(self.id, self.ee_link, bid, -1, p.JOINT_FIXED,
                                       [0, 0, 0], rpos, [0, 0, 0], rorn, [0, 0, 0, 1])
        self.bc.changeConstraint(cid, maxForce=60)
        self.held = (best, cid, rpos, rorn)
        self.events.append('grasped %s' % best)
        return True

    def _release(self):
        name, cid = self.held[:2]
        self.bc.removeConstraint(cid)
        self.held = None
        self._pending_land.append((name, self.t + 1.0))
        self.events.append('released %s' % name)

    def _check_landings(self):
        keep = []
        for name, t in self._pending_land:
            if self.t < t:
                keep.append((name, t))
                continue
            bid = self.objects[name]
            pos = self.bc.getBasePositionAndOrientation(bid)[0]
            where = 'floor'
            for c in self.bc.getContactPoints(bodyA=bid):
                if c[2] in self.surfaces:
                    where = self.surfaces[c[2]]
                    break
            self.events.append('landed %s on %s at %.2f %.2f %.2f' % (name, where, *pos))
        self._pending_land = keep

    def holding(self):
        return self.held[0] if self.held else None

    # ------------------------------------------------------------------ scripted pick / place
    def start_routine(self, kind):
        if kind == 'pick':
            if self.held is not None:
                self.events.append('auto_failed pick already holding %s' % self.held[0])
                return
            self._routine = self._pick()
        elif kind == 'place':
            if self.held is None:
                self.events.append('auto_failed place not holding anything')
                return
            self._routine = self._place()
        else:
            return
        self.mode = 'auto'
        self._requested = 'stow'      # routines finish with the arm folded

    def _goto(self, local, timeout=3.0, tol=0.012):
        self._auto_target = np.asarray(local, float)
        t_end = self.t + timeout
        while self.t < t_end and self.ee_error(self._auto_target) > tol:
            yield

    def _wait(self, sec):
        t_end = self.t + sec
        while self.t < t_end:
            yield

    def _pick(self):
        best, best_d = None, 1e9
        for name, bid in self.objects.items():
            loc = self.to_local(self.bc.getBasePositionAndOrientation(bid)[0])
            if 0.2 < loc[0] < 0.72 and abs(loc[1]) < 0.38 and -0.3 < loc[2] < 0.6:
                d = math.hypot(loc[0] - 0.45, loc[1])
                if d < best_d:
                    best, best_d = (name, loc), d
        if best is None:
            self.events.append('auto_failed pick no object within reach')
            self.mode = 'stow'
            return
        name, loc = best
        self._apply_gripper(1.0)
        self._auto_target = self.to_local(self.ee_world())
        yield from self._goto([loc[0], loc[1], loc[2] + 0.15], timeout=4.0, tol=0.02)
        yield from self._goto([loc[0], loc[1], loc[2] + 0.005], timeout=3.0)
        yield from self._wait(0.3)
        self._apply_gripper(0.0)
        yield from self._wait(0.4)
        yield from self._goto([loc[0], loc[1], loc[2] + 0.2], timeout=3.0, tol=0.02)
        ok = self.held is not None
        self.events.append('auto_done pick %s' % (name if ok else 'failed'))
        self.mode = 'stow'

    def surface_height(self, local_xy):
        """Height (local z) of the first surface under a point in front of the arm."""
        top = self.to_world([local_xy[0], local_xy[1], 0.9])
        bot = self.to_world([local_xy[0], local_xy[1], -0.6])
        hit = self.bc.rayTest(top.tolist(), bot.tolist())[0]
        if hit[0] < 0 or hit[0] == self.id or hit[0] in self.objects.values():
            return None, hit[0]
        return self.to_local(hit[3])[2], hit[0]

    def _place(self, x=0.5, y=0.0):
        z, body = self.surface_height((x, y))
        if z is None or body not in self.surfaces:
            self.events.append('auto_failed place no shelf or table in front of the robot')
            self.mode = 'stow'
            return
        h = 0.5 * 0.05 + 0.012
        self._auto_target = self.to_local(self.ee_world())
        yield from self._goto([x, y, z + h + 0.15], timeout=4.0, tol=0.02)
        yield from self._goto([x, y, z + h], timeout=3.0)
        yield from self._wait(0.2)
        self._apply_gripper(1.0)
        yield from self._wait(0.5)
        yield from self._goto([x, y, z + h + 0.18], timeout=3.0, tol=0.02)
        self.events.append('auto_done place on %s' % self.surfaces[body])
        self.mode = 'stow'

    # ------------------------------------------------------------------ main step
    def step(self, dt_tick=1.0 / 60.0, substeps=4):
        if self.mode == 'auto' and self._routine is not None:
            try:
                next(self._routine)
            except StopIteration:
                self._routine = None
                if self.mode == 'auto':
                    self.mode = 'stow'
        sub = dt_tick / substeps
        for _ in range(substeps):
            self._move_base(sub)
            self._drive_arm()
            self.bc.stepSimulation()
            self.t += sub
        self._check_landings()

    def joint_positions(self):
        js = self.bc.getJointStates(self.id, self.arm_joints + self.finger_joints)
        return [s[0] for s in js]
