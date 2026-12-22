# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Fit out a sealed room: a liner on the walls, boards on the floor, framed notices, furniture.

Everything is drawn only. The room cannot be entered, so nothing here has a collision and the
map and the sensors never see it. Procedural pieces are boxes and cylinders; the cot and the
task lamps are Fuel meshes placed with fuel_model.
"""

import math
import shutil
import xml.etree.ElementTree as ET

import numpy as np
from robot_simulation.hallway import box, oriented_box, textured_box
from robot_simulation.props import (
    BRASS, DOOR_PANEL, GILT, MARBLE, SET_BODY, SET_GLASS, SHADE, TRIM_WHITE, WOOD_CREAM,
    WOOD_DRAWER,
)

LINER_REPEAT = 0.5      # metres of wall per repeat of the liner pattern
DECK_REPEAT = 1.2       # metres of floor per repeat of the board pattern
SKIRT = 0.12            # height of the white skirting
LINER_THICKNESS = 0.004
DECK_TOP = 0.006
MAT_TOP = 0.012
FRAME_BAR = 0.05
FRAME_DEPTH = 0.04


def texture_material(output, name, texture):
    """Write a textured material beside the generated meshes, copying its image."""
    target = output / f'{name}.mtl'
    if target.exists():
        return
    shutil.copyfile(texture, output / f'{name}.png')
    target.write_text(f'newmtl {name}\nKd 1 1 1\nKa 0 0 0\nKs 0 0 0\nd 1\nPr 0.7\nPm 0\n'
                      f'map_Kd {name}.png\n')


def _liner_uv(point, normal):
    along = point[0] if abs(normal[1]) > .5 or abs(normal[2]) > .5 else point[1]
    return along / LINER_REPEAT, point[2] / LINER_REPEAT


def _deck_uv(point, normal):
    return point[0] / DECK_REPEAT, point[1] / DECK_REPEAT


def add_liner(link, assets, output, room, height, world_rect, textures):
    """Cover a room's inner faces with the liner and skirting, and floor it with boards."""
    texture_material(output, 'wall_liner', textures / 'wall_liner' / 'liner_gold.png')
    texture_material(output, 'plank_deck', textures / 'plank_deck' / 'deck_boards.png')
    x0, y0, x1, y1 = world_rect
    t, h = LINER_THICKNESS, height - 0.04
    for low, high in (((x0, y0, SKIRT), (x1, y0 + t, h)), ((x0, y1 - t, SKIRT), (x1, y1, h)),
                      ((x0, y0, SKIRT), (x0 + t, y1, h)), ((x1 - t, y0, SKIRT), (x1, y1, h))):
        textured_box(link, assets, output, 'visual', low, high, 'wall_liner', _liner_uv)
    skirt = 0.012
    for low, high in (((x0, y0, 0), (x1, y0 + skirt, SKIRT)),
                      ((x0, y1 - skirt, 0), (x1, y1, SKIRT)),
                      ((x0, y0, 0), (x0 + skirt, y1, SKIRT)),
                      ((x1 - skirt, y0, 0), (x1, y1, SKIRT))):
        box(link, 'visual', low, high, TRIM_WHITE)
    # A thin white rail around the top of the walls (a ring, never a slab across the room).
    for low, high in (((x0, y0, h), (x1, y0 + skirt, h + 0.02)),
                      ((x0, y1 - skirt, h), (x1, y1, h + 0.02)),
                      ((x0, y0, h), (x0 + skirt, y1, h + 0.02)),
                      ((x1 - skirt, y0, h), (x1, y1, h + 0.02))):
        box(link, 'visual', low, high, TRIM_WHITE)
    textured_box(link, assets, output, 'visual', (x0, y0, 0), (x1, y1, DECK_TOP), 'plank_deck',
                 _deck_uv)


def add_mat(link, assets, output, world_rect, textures):
    """Lay the patterned mat as a thin slab on the boards."""
    texture_material(output, 'floor_mat', textures / 'floor_mat' / 'mat_floral.png')
    x0, y0, x1, y1 = world_rect

    def uv(point, normal):
        return (point[1] - y0) / (y1 - y0), (point[0] - x0) / (x1 - x0)

    textured_box(link, assets, output, 'visual', (x0, y0, DECK_TOP), (x1, y1, MAT_TOP),
                 'floor_mat', uv)


def add_notice(link, assets, output, art, centre, normal, width, z0, z1, textures):
    """
    Hang a framed picture on a wall.

    centre is the world point on the wall face and normal the world direction into the room.
    """
    name = f'notice_{art}'
    texture_material(output, name, textures / 'framed_notice' / f'{name}.png')
    normal = np.asarray(normal, float)
    tangent = np.array([-normal[1], normal[0]])
    height = z1 - z0

    def span(along, depth, z):
        corners = [np.asarray(centre) + tangent * a + normal * d for a in along for d in depth]
        low, high = np.min(corners, axis=0), np.max(corners, axis=0)
        return (low[0], low[1], z[0]), (high[0], high[1], z[1])

    half = width / 2
    axis = 0 if abs(tangent[0]) > .5 else 1
    low, high = span((-half, half), (0.012, 0.018), (z0, z1))

    def uv(point, _normal):
        u = (point[axis] - low[axis]) / (high[axis] - low[axis])
        return (u if tangent[axis] > 0 else 1 - u), (point[2] - z0) / height

    textured_box(link, assets, output, 'visual', low, high, name, uv)
    bar = FRAME_BAR
    for along, z in (((-half - bar, half + bar), (z0 - bar, z0)),
                     ((-half - bar, half + bar), (z1, z1 + bar)),
                     ((-half - bar, -half), (z0 - bar, z1 + bar)),
                     ((half, half + bar), (z0 - bar, z1 + bar))):
        box(link, 'visual', *span(along, (0, FRAME_DEPTH), z), GILT)


class Local:
    """Place boxes and cylinders in an item's own frame: x to its front, y to its left."""

    def __init__(self, link, position, yaw):
        self.link, self.position, self.yaw = link, np.asarray(position, float), yaw

    def _world(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.position[0] + c * x - s * y, self.position[1] + s * x + c * y

    def box(self, x0, x1, y0, y1, z0, z1, material):
        """Add a visual box between local coordinates."""
        wx, wy = self._world((x0 + x1) / 2, (y0 + y1) / 2)
        oriented_box(self.link, 'visual', np.array([wx, wy, (z0 + z1) / 2]),
                     (x1 - x0, y1 - y0, z1 - z0), self.yaw, material)

    def cylinder(self, x, y, z0, z1, radius, material):
        """Add a vertical visual cylinder."""
        wx, wy = self._world(x, y)
        item = ET.SubElement(self.link, 'visual', name=material)
        ET.SubElement(item, 'origin', xyz=f'{wx:.5f} {wy:.5f} {(z0 + z1) / 2:.5f}', rpy='0 0 0')
        ET.SubElement(ET.SubElement(item, 'geometry'), 'cylinder', radius=f'{radius:.4f}',
                      length=f'{z1 - z0:.4f}')


def _drawers(local, depth, width, z0, z1, rows, columns):
    """Add drawer fronts with brass pulls on a face at local x = depth / 2."""
    front = depth / 2
    cell_w, cell_h = width / columns, (z1 - z0) / rows
    for r in range(rows):
        for c in range(columns):
            y0 = -width / 2 + c * cell_w + 0.02
            y1 = -width / 2 + (c + 1) * cell_w - 0.02
            z_low, z_high = z0 + r * cell_h + 0.015, z0 + (r + 1) * cell_h - 0.015
            local.box(front, front + 0.012, y0, y1, z_low, z_high, WOOD_DRAWER)
            mid, zm = (y0 + y1) / 2, (z_low + z_high) / 2
            local.box(front + 0.012, front + 0.03, mid - 0.06, mid + 0.06, zm - 0.007,
                      zm + 0.007, BRASS)


def storage_unit(local, width, depth, height):
    """Build a low chest of drawers."""
    local.box(-depth / 2, depth / 2, -width / 2, width / 2, 0.06, height - 0.04, WOOD_CREAM)
    local.box(-depth / 2 + .03, depth / 2 - .03, -width / 2 + .03, width / 2 - .03, 0, 0.06,
              WOOD_DRAWER)
    local.box(-depth / 2 - 0.015, depth / 2 + 0.02, -width / 2 - 0.02, width / 2 + 0.02,
              height - 0.04, height, WOOD_DRAWER)
    _drawers(local, depth, width, 0.1, height - 0.06, 3, 2)


def tall_storage(local, width, depth, height):
    """Build a tall wardrobe with two panelled doors."""
    local.box(-depth / 2, depth / 2, -width / 2, width / 2, 0.08, height - 0.1, WOOD_CREAM)
    local.box(-depth / 2 - 0.03, depth / 2 + 0.03, -width / 2 - 0.03, width / 2 + 0.03,
              height - 0.1, height, WOOD_DRAWER)
    local.box(-depth / 2 + .02, depth / 2 - .02, -width / 2 + .02, width / 2 - .02, 0, 0.08,
              WOOD_DRAWER)
    front = depth / 2
    for side in (-1, 1):
        y0, y1 = (0.015, width / 2 - 0.04) if side > 0 else (-width / 2 + 0.04, -0.015)
        local.box(front, front + 0.014, y0, y1, 0.16, height - 0.18, WOOD_DRAWER)
        local.box(front + 0.014, front + 0.022, y0 + 0.06, y1 - 0.06, 0.28, height - 0.3,
                  WOOD_CREAM)
        edge = 0.05 * side
        local.box(front + 0.014, front + 0.034, edge - 0.008, edge + 0.008, height / 2 - 0.1,
                  height / 2 + 0.1, BRASS)


def support_beam(local, height=1.0):
    """Build a round marble column on a square plinth, with a square capital."""
    local.box(-0.19, 0.19, -0.19, 0.19, 0, 0.08, MARBLE)
    local.cylinder(0, 0, 0.08, height - 0.07, 0.13, MARBLE)
    local.cylinder(0, 0, 0.08, 0.14, 0.155, MARBLE)
    local.cylinder(0, 0, height - 0.13, height - 0.07, 0.15, MARBLE)
    local.box(-0.17, 0.17, -0.17, 0.17, height - 0.07, height, MARBLE)


def crt_monitor(local, z):
    """Build a small box television with a deep back, a dark screen and two knobs."""
    local.box(-0.12, 0.2, -0.25, 0.25, z, z + 0.4, SET_BODY)
    local.box(-0.34, -0.12, -0.19, 0.19, z + 0.04, z + 0.34, SET_BODY)
    local.box(0.2, 0.208, -0.2, 0.14, z + 0.04, z + 0.36, SET_GLASS)
    local.box(0.2, 0.212, 0.17, 0.23, z + 0.26, z + 0.34, BRASS)
    local.box(0.2, 0.212, 0.17, 0.23, z + 0.06, z + 0.14, BRASS)


def table_lamp(local, z):
    """Build a lamp: a brass base and stem under a cream shade."""
    local.cylinder(0, 0, z, z + 0.03, 0.08, BRASS)
    local.cylinder(0, 0, z + 0.03, z + 0.3, 0.018, BRASS)
    local.cylinder(0, 0, z + 0.28, z + 0.5, 0.15, SHADE)


def door_frame(local, width, height):
    """Build a closed white panelled door in a white frame, with a gold lever on the right."""
    reach, casing = 0.05, 0.08
    for side in (-1, 1):
        y0, y1 = sorted((side * width / 2, side * (width / 2 + casing)))
        local.box(0, reach, y0, y1, 0, height + casing, TRIM_WHITE)
    local.box(0, reach, -width / 2 - casing, width / 2 + casing, height, height + casing,
              TRIM_WHITE)
    local.box(0, reach + 0.02, -width / 2 - casing - 0.03, width / 2 + casing + 0.03,
              height + casing, height + casing + 0.04, TRIM_WHITE)
    local.box(0, 0.04, -width / 2, width / 2, 0, height, TRIM_WHITE)
    # Two tall and two short raised panels on the leaf.
    third = width / 2 - 0.12
    for y0, y1 in ((-third, -0.04), (0.04, third)):
        local.box(0.04, 0.048, y0, y1, 0.2, height * 0.5 - 0.05, DOOR_PANEL)
        local.box(0.04, 0.048, y0, y1, height * 0.5 + 0.05, height - 0.2, DOOR_PANEL)
    # Gold rose, lever and latch plate, a metre up on the side away from the hinge.
    z = 1.0
    local.box(0.04, 0.05, width / 2 - 0.12, width / 2 - 0.06, z - 0.03, z + 0.03, BRASS)
    local.box(0.05, 0.085, width / 2 - 0.095, width / 2 - 0.085, z - 0.012, z + 0.012, BRASS)
    local.box(0.075, 0.085, width / 2 - 0.2, width / 2 - 0.085, z - 0.012, z + 0.012, BRASS)
    local.box(0.04, 0.048, width / 2 - 0.115, width / 2 - 0.065, z - 0.15, z - 0.1, BRASS)


BUILDERS = {
    'door_frame': lambda b, i: door_frame(b, i.get('width', 0.9), i.get('height', 2.1)),
    'storage_unit': lambda b, i: storage_unit(b, i.get('width', 1.6), i.get('depth', 0.5),
                                              i.get('height', 0.9)),
    'tall_storage': lambda b, i: tall_storage(b, i.get('width', 1.0), i.get('depth', 0.6),
                                              i.get('height', 1.95)),
    'support_beam': lambda b, i: support_beam(b, i.get('height', 1.0)),
    'crt_monitor': lambda b, i: crt_monitor(b, i.get('z', 0.0)),
    'table_lamp': lambda b, i: table_lamp(b, i.get('z', 0.0)),
}
