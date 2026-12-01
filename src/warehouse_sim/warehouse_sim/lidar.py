"""Simulated 2D lidar using PyBullet ray casting. No ROS."""
import math

import numpy as np


class Lidar2D:
    def __init__(self, bc, n_rays=360, range_min=0.12, range_max=12.0, height=0.20,
                 start_offset=0.31, noise_std=0.01, seed=0):
        """start_offset: rays start this far from the centre so they do not hit
        the robot's own chassis (the base radius is 0.28 m)."""
        self.bc = bc
        self.n = n_rays
        self.range_min, self.range_max = range_min, range_max
        self.height = height
        self.start = start_offset
        self.noise = noise_std
        self.angle_min = -math.pi
        self.angle_increment = 2 * math.pi / n_rays
        self.angles = self.angle_min + self.angle_increment * np.arange(n_rays)
        self.rng = np.random.default_rng(seed)

    def scan(self, x, y, yaw):
        """Ranges (m) in the laser frame, angle_min=-pi, counter-clockwise.
        Rays that hit nothing are +inf."""
        a = self.angles + yaw
        c, s = np.cos(a), np.sin(a)
        z = self.height
        frm = np.stack([x + self.start * c, y + self.start * s, np.full(self.n, z)], 1)
        to = np.stack([x + self.range_max * c, y + self.range_max * s, np.full(self.n, z)], 1)
        res = self.bc.rayTestBatch(frm.tolist(), to.tolist())
        frac = np.array([r[2] for r in res])
        hit = np.array([r[0] for r in res]) >= 0
        rng = self.start + frac * (self.range_max - self.start)
        rng = rng + self.rng.normal(0.0, self.noise, self.n)
        rng[~hit] = np.inf
        return rng

    def front_range(self, ranges, half_width_deg=8.0):
        """Smallest range within +-half_width of straight ahead."""
        mask = np.abs(self.angles) <= math.radians(half_width_deg)
        return float(np.min(ranges[mask]))
