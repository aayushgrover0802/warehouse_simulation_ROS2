"""One-Euro filter (Casiez et al.) for smoothing noisy keypoints without much lag.

Pure Python/NumPy, no ROS dependency.
"""
import math

import numpy as np


def _alpha(cutoff, dt):
    tau = 1.0 / (2.0 * math.pi * cutoff)
    return 1.0 / (1.0 + tau / dt)


class OneEuroFilter:
    """Low-pass filter whose cutoff rises with signal speed.

    mincutoff: Hz, smoothing when the hand is still (lower = smoother, more lag)
    beta:      how quickly the cutoff opens up when the hand moves fast
    """

    def __init__(self, mincutoff=1.0, beta=2.0, dcutoff=1.0):
        self.mincutoff = mincutoff
        self.beta = beta
        self.dcutoff = dcutoff
        self.reset()

    def reset(self):
        self._x = None
        self._dx = None
        self._t = None

    def __call__(self, x, t):
        x = np.asarray(x, dtype=float)
        if self._x is None:
            self._x = x.copy()
            self._dx = np.zeros_like(x)
            self._t = t
            return x.copy()

        dt = max(t - self._t, 1e-3)
        self._t = t
        dx = (x - self._x) / dt
        a_d = _alpha(self.dcutoff, dt)
        self._dx = a_d * dx + (1.0 - a_d) * self._dx
        cutoff = self.mincutoff + self.beta * float(np.linalg.norm(self._dx))
        a = _alpha(cutoff, dt)
        self._x = a * x + (1.0 - a) * self._x
        return self._x.copy()
