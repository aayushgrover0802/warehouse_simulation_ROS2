"""Warehouse layout: the single source of truth for the simulated world.

Used by the PyBullet world builder and by the ground-truth map generator, so the
two always agree. No ROS or PyBullet dependency.

World frame: x east, y north, z up, metres. The robot spawns at the origin
facing +x, so the SLAM `map` frame starts aligned with this world frame.

    y
    ^   +------------------------------------------------------+
    |   | crates                 [====== rack A ======]   [ D ] |
    |   |                           ^ dock A                    |
    |   |        o pillar                         o pillar       |
    |   | (home) R ->                 v dock B          crates  |
    |   |                        [====== rack B ======]         |
    |   |                                                       |
    |   |                                    v dock C          |
    |   |        v pick      [== rack C ==]                     |
    |   |   [ pick counter ]                                    |
    +---+------------------------------------------------------+--> x
"""

# Interior of the building (walls sit just outside these limits)
X_MIN, X_MAX = -1.5, 11.5
Y_MIN, Y_MAX = -5.5, 5.5
WALL_T = 0.15
WALL_H = 2.5

COUNTER_H = 0.45          # pick counter top
DECK_H = 0.45             # rack bottom deck (where objects are placed)
OBJECT_SIZE = 0.05        # graspable cube edge

GREY = (0.55, 0.55, 0.58, 1)
WALL = (0.82, 0.82, 0.78, 1)
RACK_BLUE = (0.15, 0.35, 0.75, 1)
RACK_ORANGE = (0.95, 0.55, 0.1, 1)
WOOD = (0.72, 0.55, 0.33, 1)
CRATE = (0.6, 0.45, 0.25, 1)
COUNTER = (0.3, 0.6, 0.35, 1)


def _box(name, cx, cy, cz, sx, sy, sz, color, kind='static'):
    return {'name': name, 'center': (cx, cy, cz), 'size': (sx, sy, sz),
            'color': color, 'kind': kind}


def _rack(name, cx, cy, length, depth, along='x'):
    """A pallet rack: solid bottom deck (lidar sees it), four posts, top shelf."""
    sx, sy = (length, depth) if along == 'x' else (depth, length)
    parts = [_box(name + '_deck', cx, cy, DECK_H / 2, sx, sy, DECK_H, RACK_BLUE, 'surface')]
    px, py = sx / 2 - 0.04, sy / 2 - 0.04
    for i, (dx, dy) in enumerate([(px, py), (px, -py), (-px, py), (-px, -py)]):
        parts.append(_box('%s_post%d' % (name, i), cx + dx, cy + dy, 0.95,
                          0.07, 0.07, 1.9, RACK_ORANGE))
    parts.append(_box(name + '_shelf', cx, cy, 1.25, sx, sy, 0.04, RACK_ORANGE, 'surface'))
    parts.append(_box(name + '_top', cx, cy, 1.85, sx, sy, 0.04, RACK_ORANGE, 'surface'))
    # some boxes already stored on the upper shelf (visual clutter)
    for k, f in enumerate((-0.3, 0.05, 0.32)):
        ox, oy = (f * sx, 0) if along == 'x' else (0, f * sy)
        parts.append(_box('%s_stock%d' % (name, k), cx + ox, cy + oy, 1.27 + 0.15,
                          0.35, 0.35, 0.30, CRATE))
    return parts


def static_boxes():
    """Every static box in the world (walls, racks, counter, pillars, crates)."""
    cx, cy = (X_MIN + X_MAX) / 2, (Y_MIN + Y_MAX) / 2
    lx, ly = X_MAX - X_MIN, Y_MAX - Y_MIN
    t = WALL_T
    out = [
        _box('wall_south', cx, Y_MIN - t / 2, WALL_H / 2, lx + 2 * t, t, WALL_H, WALL),
        _box('wall_north', cx, Y_MAX + t / 2, WALL_H / 2, lx + 2 * t, t, WALL_H, WALL),
        _box('wall_west', X_MIN - t / 2, cy, WALL_H / 2, t, ly, WALL_H, WALL),
        _box('wall_east', X_MAX + t / 2, cy, WALL_H / 2, t, ly, WALL_H, WALL),
        # pick station: a counter against the south wall
        _box('pick_counter', 2.5, -4.9, COUNTER_H / 2, 1.6, 0.6, COUNTER_H, COUNTER, 'surface'),
        # pillars
        _box('pillar_1', 3.5, 1.6, WALL_H / 2, 0.4, 0.4, WALL_H, GREY),
        _box('pillar_2', 8.4, 1.3, WALL_H / 2, 0.4, 0.4, WALL_H, GREY),
        # crate stacks
        _box('crates_1', 0.2, 4.6, 0.45, 1.0, 1.0, 0.9, CRATE),
        _box('crates_2', 1.4, 4.7, 0.35, 0.8, 0.8, 0.7, CRATE),
        _box('crates_3', 10.8, 0.4, 0.5, 1.0, 1.2, 1.0, CRATE),
        _box('crates_4', -0.9, -4.7, 0.4, 0.9, 0.9, 0.8, CRATE),
    ]
    out += _rack('rack_A', 6.0, 3.0, 2.4, 0.6)
    out += _rack('rack_B', 6.0, -0.5, 2.4, 0.6)
    out += _rack('rack_C', 9.5, -3.8, 2.4, 0.6)
    out += _rack('rack_D', 10.6, 4.4, 1.6, 0.6, along='y')
    return out


def graspable_objects():
    """Small cubes waiting on the pick counter (dynamic, can be picked up)."""
    z = COUNTER_H + OBJECT_SIZE / 2 + 0.001
    return [
        {'name': 'box_red', 'pos': (2.25, -4.75, z), 'color': (0.9, 0.1, 0.1, 1)},
        {'name': 'box_green', 'pos': (2.5, -4.75, z), 'color': (0.1, 0.8, 0.2, 1)},
        {'name': 'box_blue', 'pos': (2.75, -4.75, z), 'color': (0.1, 0.3, 0.95, 1)},
    ]


SPAWN = (0.0, 0.0, 0.0)  # x, y, yaw of the robot at start (= map origin)
