"""Write a ground-truth occupancy map (PGM + YAML) straight from layout.py.

This is a reference / fallback map. The intended workflow builds the map with
SLAM (mapping launch); this one lets navigation run before that, and gives a
ground truth to compare the SLAM map against.

    ros2 run warehouse_sim make_gt_map --out ~/maps/warehouse_gt
"""
import argparse
import os

import numpy as np

from . import layout
from .robot import LASER_HEIGHT


def rasterize(resolution=0.05, margin=0.5, slice_z=LASER_HEIGHT):
    x0, y0 = layout.X_MIN - layout.WALL_T - margin, layout.Y_MIN - layout.WALL_T - margin
    x1, y1 = layout.X_MAX + layout.WALL_T + margin, layout.Y_MAX + layout.WALL_T + margin
    w = int(round((x1 - x0) / resolution))
    h = int(round((y1 - y0) / resolution))
    grid = np.full((h, w), 205, np.uint8)            # unknown outside the building
    xs = x0 + (np.arange(w) + 0.5) * resolution
    ys = y0 + (np.arange(h) + 0.5) * resolution
    X, Y = np.meshgrid(xs, ys)
    inside = (X >= layout.X_MIN) & (X <= layout.X_MAX) & (Y >= layout.Y_MIN) & (Y <= layout.Y_MAX)
    grid[inside] = 254
    for b in layout.static_boxes():
        (cx, cy, cz), (sx, sy, sz) = b['center'], b['size']
        if not (cz - sz / 2 <= slice_z <= cz + sz / 2):
            continue                                  # not in the lidar plane
        occ = (np.abs(X - cx) <= sx / 2) & (np.abs(Y - cy) <= sy / 2)
        grid[occ] = 0
    return np.flipud(grid), (x0, y0), resolution    # PGM row 0 = top (max y)


def write(path_stem, resolution=0.05):
    grid, (x0, y0), res = rasterize(resolution)
    d = os.path.dirname(os.path.abspath(path_stem))
    os.makedirs(d, exist_ok=True)
    pgm = path_stem + '.pgm'
    with open(pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (grid.shape[1], grid.shape[0]))
        f.write(grid.tobytes())
    with open(path_stem + '.yaml', 'w') as f:
        f.write('image: %s\nmode: trinary\nresolution: %.3f\norigin: [%.3f, %.3f, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n'
                % (os.path.basename(pgm), res, x0, y0))
    return path_stem + '.yaml'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', default=os.path.expanduser('~/maps/warehouse_gt'))
    ap.add_argument('--resolution', type=float, default=0.05)
    a, _ = ap.parse_known_args()
    print('wrote', write(os.path.expanduser(a.out), a.resolution))


if __name__ == '__main__':
    main()
