"""Hand gestures from MediaPipe Hands landmarks. Pure NumPy, no ROS/MediaPipe.

MediaPipe Hands gives 21 landmarks per hand:
  0 wrist, thumb 1-4, index 5-8, middle 9-12, ring 13-16, pinky 17-20
  (for each finger: MCP, PIP, DIP, TIP).

Two gestures are used:
  * Gripper hand (the arm that drives the robot): open hand -> gripper open,
    fist -> gripper closed. Hysteresis and a few frames of debounce stop the
    gripper from chattering.
  * Command hand (the other hand): raise it above the shoulder and hold up
    N fingers (0 = fist) for `hold_s` seconds to send a command.
"""
import numpy as np

FINGERS = ((5, 6, 8), (9, 10, 12), (13, 14, 16), (17, 18, 20))  # MCP, PIP, TIP


def extended_fingers(lm, ratio=1.1):
    """Return 4 booleans (index, middle, ring, pinky): True if the finger is straight.

    lm: (21, 3) array. A finger counts as extended when its tip is clearly
    farther from the wrist than its middle (PIP) joint. Using distances from
    the wrist makes the test independent of how the hand is rotated.
    """
    lm = np.asarray(lm, float)
    w = lm[0]
    out = []
    for _, pip, tip in FINGERS:
        out.append(np.linalg.norm(lm[tip] - w) > ratio * np.linalg.norm(lm[pip] - w))
    return out


def count_fingers(lm):
    return int(sum(extended_fingers(lm)))


class GripperGesture:
    """open hand -> 'open', fist -> 'closed', with hysteresis and debounce."""

    def __init__(self, frames=3):
        self.frames = frames
        self.state = None          # None until a hand has been seen
        self._cand = None
        self._n = 0

    def update(self, lm):
        if lm is None:
            return self.state      # keep the last state when the hand is lost
        n = count_fingers(lm)
        if n <= 1:
            cand = 'closed'
        elif n >= 3:
            cand = 'open'
        else:
            cand = self.state      # 2 fingers: ambiguous, keep current
        if cand is None or cand == self.state:
            self._cand, self._n = None, 0
            return self.state
        if cand == self._cand:
            self._n += 1
        else:
            self._cand, self._n = cand, 1
        if self._n >= self.frames:
            self.state, self._cand, self._n = cand, None, 0
        return self.state


class CommandGesture:
    """Raised hand showing the same finger count for hold_s seconds fires once."""

    def __init__(self, hold_s=2.0, cooldown_s=3.0):
        self.hold_s, self.cooldown_s = hold_s, cooldown_s
        self._count = None
        self._since = 0.0
        self._block_until = -1e9

    def update(self, count, raised, t):
        """count: fingers shown (0-4) or None. Returns (fired_count or None, progress 0-1)."""
        if count is None or not raised or t < self._block_until:
            self._count = None
            return None, 0.0
        if count != self._count:
            self._count, self._since = count, t
            return None, 0.0
        prog = min(1.0, (t - self._since) / self.hold_s)
        if prog >= 1.0:
            self._count = None
            self._block_until = t + self.cooldown_s
            return count, 1.0
        return None, prog


def assign_hands(hand_wrists, own_wrist, other_wrist, max_dist=0.2):
    """Match detected hands to the body's wrists (all in normalised image xy).

    Returns (gripper_hand_index, command_hand_index), each possibly None.
    MediaPipe's own left/right labels assume a mirrored image, so matching each
    hand to the Pose wrist it sits on is more reliable.
    """
    grip = cmd = None
    best_g = best_c = max_dist
    for i, hw in enumerate(hand_wrists):
        hw = np.asarray(hw, float)
        if own_wrist is not None:
            d = np.linalg.norm(hw - np.asarray(own_wrist, float))
            if d < best_g:
                grip, best_g = i, d
        if other_wrist is not None:
            d = np.linalg.norm(hw - np.asarray(other_wrist, float))
            if d < best_c:
                cmd, best_c = i, d
    if grip is not None and grip == cmd:
        cmd = None
    return grip, cmd
