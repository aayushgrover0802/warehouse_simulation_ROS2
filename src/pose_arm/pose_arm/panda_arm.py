"""Franka Panda in PyBullet with position-target IK. No ROS dependency.

Uses the Panda URDF shipped with pybullet_data, so nothing needs downloading.
"""
import math

import numpy as np
import pybullet as p
import pybullet_data
from pybullet_utils import bullet_client

ARM_JOINTS = list(range(7))      # panda_joint1..7
FINGER_JOINTS = [9, 10]          # panda_finger_joint1/2
EE_LINK = 11                     # grasp target frame in pybullet's panda.urdf
REST_POSE = [0.0, -0.5, 0.0, -2.2, 0.0, 1.7, 0.785]
FINGER_OPEN = 0.04               # metres per finger

JOINT_NAMES = ['panda_joint%d' % i for i in range(1, 8)] + \
              ['panda_finger_joint1', 'panda_finger_joint2']


class PandaArm:
    def __init__(self, gui=True, time_step=1.0 / 240.0, max_joint_vel=2.5):
        self.bc = bullet_client.BulletClient(
            connection_mode=p.GUI if gui else p.DIRECT)
        bc = self.bc
        bc.setAdditionalSearchPath(pybullet_data.getDataPath())
        bc.setGravity(0, 0, -9.81)
        bc.setTimeStep(time_step)
        if gui:
            bc.configureDebugVisualizer(bc.COV_ENABLE_GUI, 0)
            bc.resetDebugVisualizerCamera(1.5, 50, -30, [0.35, 0.0, 0.3])

        bc.loadURDF('plane.urdf')
        self.robot = bc.loadURDF('franka_panda/panda.urdf', [0, 0, 0],
                                 useFixedBase=True)
        self.max_joint_vel = max_joint_vel

        # Movable joints in index order: IK returns one value per entry.
        movable = [i for i in range(bc.getNumJoints(self.robot))
                   if bc.getJointInfo(self.robot, i)[2] != p.JOINT_FIXED]
        self._movable = movable
        infos = [bc.getJointInfo(self.robot, i) for i in movable]
        self._lower = [j[8] for j in infos]
        self._upper = [j[9] for j in infos]
        self._range = [u - l for l, u in zip(self._lower, self._upper)]
        self._rest = list(REST_POSE) + [FINGER_OPEN, FINGER_OPEN]

        # End effector points straight down.
        self.ee_orn = bc.getQuaternionFromEuler([math.pi, 0.0, 0.0])

        for j, q in zip(ARM_JOINTS, REST_POSE):
            bc.resetJointState(self.robot, j, q)
        for j in FINGER_JOINTS:
            bc.resetJointState(self.robot, j, FINGER_OPEN)

        self.target = np.array(self.ee_position())
        self.gripper = 1.0  # 1 = open, 0 = closed

        # Small sphere showing the commanded target (visual only).
        vis = bc.createVisualShape(p.GEOM_SPHERE, radius=0.025,
                                   rgbaColor=[0.1, 0.9, 0.2, 0.8])
        self._marker = bc.createMultiBody(baseMass=0, baseVisualShapeIndex=vis,
                                          basePosition=self.target.tolist())

    # -- commands ---------------------------------------------------------
    def set_target(self, xyz):
        self.target = np.asarray(xyz, float)
        self.bc.resetBasePositionAndOrientation(
            self._marker, self.target.tolist(), [0, 0, 0, 1])

    def set_gripper(self, opening):
        self.gripper = float(np.clip(opening, 0.0, 1.0))

    def step(self, substeps=4):
        bc = self.bc
        sol = bc.calculateInverseKinematics(
            self.robot, EE_LINK, self.target.tolist(), self.ee_orn,
            lowerLimits=self._lower, upperLimits=self._upper,
            jointRanges=self._range, restPoses=self._rest,
            maxNumIterations=60, residualThreshold=1e-4)
        for j in ARM_JOINTS:
            bc.setJointMotorControl2(self.robot, j, p.POSITION_CONTROL,
                                     targetPosition=sol[j], force=240.0,
                                     maxVelocity=self.max_joint_vel)
        finger = FINGER_OPEN * self.gripper
        for j in FINGER_JOINTS:
            bc.setJointMotorControl2(self.robot, j, p.POSITION_CONTROL,
                                     targetPosition=finger, force=40.0)
        for _ in range(substeps):
            bc.stepSimulation()

    # -- state ------------------------------------------------------------
    def joint_positions(self):
        js = self.bc.getJointStates(self.robot, ARM_JOINTS + FINGER_JOINTS)
        return [s[0] for s in js]

    def ee_position(self):
        return list(self.bc.getLinkState(self.robot, EE_LINK)[4])

    def ee_error(self):
        return float(np.linalg.norm(np.array(self.ee_position()) - self.target))

    def close(self):
        try:
            self.bc.disconnect()
        except Exception:
            pass
