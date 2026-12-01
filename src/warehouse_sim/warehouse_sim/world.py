"""Builds the warehouse from layout.py inside a PyBullet client. No ROS."""
import pybullet as p

from . import layout


def build_world(bc):
    """Create floor, static boxes and graspable cubes.

    Returns (static_ids, surfaces, objects):
      static_ids: {name: body id} for every static box
      surfaces:   {body id: name} for boxes something can be placed on
      objects:    {name: body id} for graspable cubes
    """
    # floor: a large flat box so it has a plain colour
    floor_c = bc.createCollisionShape(p.GEOM_PLANE)
    floor_v = bc.createVisualShape(p.GEOM_BOX, halfExtents=[30, 30, 0.001],
                                   rgbaColor=[0.78, 0.78, 0.74, 1])
    bc.createMultiBody(0, floor_c, floor_v, [0, 0, 0])
    # painted aisle lines (visual only)
    for y in (1.1, -2.0):
        v = bc.createVisualShape(p.GEOM_BOX, halfExtents=[4.5, 0.03, 0.0015],
                                 rgbaColor=[0.95, 0.8, 0.1, 1])
        bc.createMultiBody(0, -1, v, [5.5, y, 0.001])

    static_ids, surfaces = {}, {}
    for b in layout.static_boxes():
        half = [s / 2 for s in b['size']]
        c = bc.createCollisionShape(p.GEOM_BOX, halfExtents=half)
        v = bc.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=b['color'])
        bid = bc.createMultiBody(0, c, v, list(b['center']))
        static_ids[b['name']] = bid
        if b['kind'] == 'surface':
            surfaces[bid] = b['name']

    objects = {}
    h = layout.OBJECT_SIZE / 2
    for o in layout.graspable_objects():
        c = bc.createCollisionShape(p.GEOM_BOX, halfExtents=[h, h, h])
        v = bc.createVisualShape(p.GEOM_BOX, halfExtents=[h, h, h], rgbaColor=o['color'])
        bid = bc.createMultiBody(0.08, c, v, list(o['pos']))
        bc.changeDynamics(bid, -1, lateralFriction=1.0, spinningFriction=0.002)
        objects[o['name']] = bid
    return static_ids, surfaces, objects
