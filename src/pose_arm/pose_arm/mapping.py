"""Human-arm keypoints -> robot end-effector target. Pure NumPy, no ROS dependency.

Frames
------
MediaPipe world landmarks (person facing the camera): metres, origin at the hips,
    x -> right in the image, y -> DOWN, z -> AWAY from the camera.
Robot (Panda base) frame: x -> forward, y -> left, z -> up.

The mapping makes the robot act like *your* arm seen from behind:
    reach toward the camera  -> robot moves forward (+x)
    move hand to your left   -> robot moves left    (+y)
    raise hand               -> robot moves up      (+z)
"""
import numpy as np

from .filters import OneEuroFilter


def elbow_angle_deg(shoulder, elbow, wrist):
    """Interior angle at the elbow in degrees (180 = straight arm)."""
    a = np.asarray(shoulder, float) - np.asarray(elbow, float)
    b = np.asarray(wrist, float) - np.asarray(elbow, float)
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-6 or nb < 1e-6:
        return float('nan')
    c = np.clip(np.dot(a, b) / (na * nb), -1.0, 1.0)
    return float(np.degrees(np.arccos(c)))


def mp_to_robot(rel, signs=(1.0, 1.0, 1.0)):
    """Rotate a MediaPipe-world vector into the robot frame (see module doc)."""
    rel = np.asarray(rel, float)
    r = np.array([-rel[2], rel[0], -rel[1]])
    return r * np.asarray(signs, float)


class ArmMapper:
    """wrist-relative-to-shoulder -> smoothed, workspace-clipped Panda target.

    target = center + gain * (rel_robot - neutral)

    center:  where the end effector sits when your wrist is at `neutral`
    neutral: your wrist position relative to your shoulder in a relaxed
             "forearm raised in front of you" pose, in the robot frame
    gain:    how much robot motion per metre of hand motion
    lo / hi: workspace box (keeps IK targets reachable)
    signs:   flip an axis if the robot moves the wrong way for you
    """

    def __init__(self,
                 center=(0.45, 0.0, 0.40),
                 neutral=(0.25, 0.0, 0.10),
                 gain=1.2,
                 lo=(0.25, -0.35, 0.10),
                 hi=(0.58, 0.35, 0.52),
                 signs=(1.0, 1.0, 1.0),
                 mincutoff=1.0,
                 beta=2.0):
        self.center = np.asarray(center, float)
        self.neutral = np.asarray(neutral, float)
        self.gain = float(gain)
        self.lo = np.asarray(lo, float)
        self.hi = np.asarray(hi, float)
        self.signs = tuple(signs)
        self.filter = OneEuroFilter(mincutoff=mincutoff, beta=beta)

    def reset(self):
        self.filter.reset()

    def update(self, shoulder, wrist, t):
        rel = mp_to_robot(np.asarray(wrist, float) - np.asarray(shoulder, float),
                          self.signs)
        raw = self.center + self.gain * (rel - self.neutral)
        smooth = self.filter(raw, t)
        return np.clip(smooth, self.lo, self.hi)
