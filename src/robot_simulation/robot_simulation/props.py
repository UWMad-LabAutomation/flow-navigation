# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Build solid room props and a restroom sign from boxes, so every shape is original work.

All rectangles are world axis-aligned (x0, y0, x1, y1) and every shape is a primitive, so the
batched camera and the Nav2 map both see exactly what the visuals show.
"""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from robot_simulation.hallway import box, oriented_box, WALL

MACHINE = 'layout_machine'
MACHINE_DARK = 'layout_machine_dark'
HAZARD = 'layout_hazard'
SIGN = 'layout_sign'
SIGN_WHITE = 'layout_sign_white'
PANEL_GREY = 'layout_panel_grey'
WATER = 'layout_water'
CREAM = 'layout_cream'
ACCENT = 'layout_accent'
CONDUIT = 'layout_conduit'
GLASS_NAME = 'layout_glass'   # The layout's glass material, so lab_scene tints it.
FIRE_RED = 'layout_fire_red'
WRAP = 'layout_wrap'
PALLET = 'layout_pallet'
CRATE = 'layout_crate'
WOOD_CREAM, WOOD_DRAWER, BRASS = 'layout_wood_cream', 'layout_wood_drawer', 'layout_brass'
GILT, SET_BODY, SET_GLASS = 'layout_gilt', 'layout_set_body', 'layout_set_glass'
MARBLE, SHADE, TRIM_WHITE = 'layout_marble', 'layout_shade', 'layout_trim_white'
DOOR_PANEL = 'layout_door_panel'
COLOURS = {
    MACHINE: (0.52, 0.54, 0.57),
    MACHINE_DARK: (0.14, 0.15, 0.17), HAZARD: (0.90, 0.72, 0.05), SIGN: (0.08, 0.25, 0.60),
    SIGN_WHITE: (0.95, 0.95, 0.95), PANEL_GREY: (0.74, 0.76, 0.78), CONDUIT: (0.66, 0.68, 0.70),
    WATER: (0.35, 0.60, 0.85), CREAM: (0.84, 0.82, 0.74), ACCENT: (0.58, 0.58, 0.56),
    FIRE_RED: (0.72, 0.07, 0.05), WRAP: (0.88, 0.92, 0.95), PALLET: (0.55, 0.40, 0.22),
    CRATE: (0.62, 0.55, 0.42), WOOD_CREAM: (0.80, 0.74, 0.62), WOOD_DRAWER: (0.72, 0.64, 0.50),
    BRASS: (0.76, 0.60, 0.26), GILT: (0.70, 0.54, 0.20), SET_BODY: (0.20, 0.20, 0.21),
    SET_GLASS: (0.05, 0.07, 0.07), MARBLE: (0.86, 0.84, 0.78), SHADE: (0.93, 0.87, 0.70),
    TRIM_WHITE: (0.90, 0.90, 0.88), DOOR_PANEL: (0.82, 0.82, 0.80),
}
# The cardboard mesh is a cube of this side in metres; scales stretch it to each carton.
MESH_SIZE = 0.3970367


def _face(origin, normal, along, depth, z, tangent=None):
    """Return low/high corners of a slab on a face: along the face, out from it, and in z."""
    normal = np.asarray(normal, float)
    tangent = np.array([-normal[1], normal[0]]) if tangent is None else np.asarray(tangent)
    corners = [np.asarray(origin) + tangent * a + normal * d for a in along for d in depth]
    low, high = np.min(corners, axis=0), np.max(corners, axis=0)
    return (low[0], low[1], z[0]), (high[0], high[1], z[1])


def add_machine(link, rect, height, front):
    """
    Add a gray workshop machine: solid body, plinth, hazard stripe, control panel and window.

    front is the world direction (an axis) the operator faces.
    """
    x0, y0, x1, y1 = rect
    box(link, 'collision', (x0, y0, 0), (x1, y1, height), WALL)
    box(link, 'visual', (x0 + .03, y0 + .03, 0), (x1 - .03, y1 - .03, .12), MACHINE_DARK)
    box(link, 'visual', (x0, y0, .12), (x1, y1, height - .05), MACHINE)
    box(link, 'visual', (x0, y0, height - .05), (x1, y1, height), MACHINE_DARK)
    front = np.asarray(front, float)
    centre = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
    half = np.array([(x1 - x0) / 2, (y1 - y0) / 2])
    wall = centre + front * abs(front @ half)
    span = 2 * abs(np.array([-front[1], front[0]]) @ half)
    for along, z, name in (((-span / 2, span / 2), (.12, .17), HAZARD),
                           ((-span * .3, span * .3), (height * .55, height * .55 + .3),
                            MACHINE_DARK),
                           ((-span * .22, span * .22), (height * .55 + .06, height * .55 + .24),
                            SIGN)):
        low, high = _face(wall, front, along, (0, .015), z)
        box(link, 'visual', low, high, name)
    for k in range(4):
        low, high = _face(wall, front, (-span * .3 + k * span * .15, -span * .3 + k * span * .15
                                        + .04), (0, .012), (height * .55 - .25,
                                                            height * .55 - .05))
        box(link, 'visual', low, high, MACHINE_DARK)


def add_wrapped_crate(link, rect, height):
    """
    Add a crate on a pallet, shrink-wrapped in clear plastic, with a solid box collision.

    The wrap is a translucent shell a few centimetres out from the crate, with two straps.
    """
    x0, y0, x1, y1 = rect
    box(link, 'collision', (x0, y0, 0), (x1, y1, height), WALL)
    box(link, 'visual', (x0, y0, 0), (x1, y1, .13), PALLET)
    box(link, 'visual', (x0 + .01, y0 + .01, .13), (x1 - .01, y1 - .01, height - .06), CRATE)
    box(link, 'visual', (x0, y0, .13), (x1, y1, height), WRAP)
    for frac in (.35, .7):
        z = .13 + (height - .13) * frac
        box(link, 'visual', (x0 - .004, y0 - .004, z), (x1 + .004, y1 + .004, z + .03), PALLET)


def add_cartons(link, rect, layers):
    """
    Stack cartons, giving each a box collision, and return their (low, high) corners.

    layers is a list of (size_x, size_y, height, offset_x, offset_y) from the bottom up, with
    offsets measured from the rectangle's centre. Their looks come from carton_model.
    """
    cx, cy = (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2
    z, boxes = 0.0, []
    for sx, sy, h, ox, oy in layers:
        low = (cx + ox - sx / 2, cy + oy - sy / 2, z)
        high = (cx + ox + sx / 2, cy + oy + sy / 2, z + h)
        box(link, 'collision', low, high, WALL)
        boxes.append((low, high))
        z += h
    return boxes


def carton_model(boxes, mesh):
    """Return a static SDF model that draws each (low, high) box with the cardboard mesh."""
    model = ET.Element('model', name='room_cartons')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='cartons')
    for k, (low, high) in enumerate(boxes):
        size = np.subtract(high, low)
        visual = ET.SubElement(link, 'visual', name=f'carton_{k}')
        # The mesh stands on its base centre, so the pose is the box's bottom centre.
        ET.SubElement(visual, 'pose').text = (
            f'{(low[0] + high[0]) / 2:.4f} {(low[1] + high[1]) / 2:.4f} {low[2]:.4f} 0 0 0')
        shape = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        ET.SubElement(shape, 'uri').text = Path(mesh).as_uri()
        ET.SubElement(shape, 'scale').text = ' '.join(f'{v / MESH_SIZE:.5f}' for v in size)
    return model


def add_sign(link, centre, normal, z=1.5):
    """Add a blue plate with a white standing-figure pictogram on a wall face."""
    def slab(along, depth, zs, name):
        low, high = _face(centre, normal, along, depth, zs)
        box(link, 'visual', low, high, name)

    slab((-.15, .15), (0, .012), (z - .2, z + .2), SIGN)
    slab((-.04, .04), (.012, .02), (z - .06, z + .07), SIGN_WHITE)
    for side in (-1, 1):
        slab((side * .075 - .015, side * .075 + .015), (.012, .02), (z - .06, z + .07),
             SIGN_WHITE)
        slab((side * .02 - .015, side * .02 + .015), (.012, .02), (z - .16, z - .06),
             SIGN_WHITE)
    slab((-.035, .035), (.012, .02), (z + .085, z + .155), SIGN_WHITE)


# Fuel models: mesh path under worlds/props, collision box (x0, y0, x1, y1, height) in the
# model's own frame, and the angle of its front in that frame (the vending machine faces +x,
# most others -y). The boxes come from the meshes' bounding boxes.
FUEL = {
    'VendingMachine': ('vending_machine/meshes/VendingMachine.obj',
                       (-0.3, -0.4568, 0.3135, 0.4568, 1.83), 0.0),
    'MetalCabinet': ('MetalCabinet/meshes/MetalCabinet.obj', (-0.4, -0.22, 0.4, 0.22, 1.68),
                     -math.pi / 2),
    'MetalCabinetYellow': ('MetalCabinetYellow/meshes/MetalCabinetYellow.obj',
                           (-0.4, -0.22, 0.4, 0.22, 1.68), -math.pi / 2),
    'StorageRack': ('StorageRack/meshes/StorageRack.obj', (-0.63, -0.36, 0.63, 0.36, 1.74),
                    -math.pi / 2),
    'SquareShelf': ('SquareShelf/meshes/SquareShelf.obj', (-0.38, -0.2, 0.38, 0.19, 0.77),
                    -math.pi / 2),
    'Fridge': ('Fridge/meshes/Fridge.obj', (-0.29, -0.27, 0.29, 0.27, 1.56), -math.pi / 2),
    'InstrumentCart1': ('InstrumentCart1/meshes/InstrumentCart1.obj',
                        (-0.3, -0.28, 0.3, 0.24, 1.38), -math.pi / 2),
    '55gal_Drum': ('55gal_Drum/base_visual.glb', (-0.297, -0.297, 0.297, 0.297, 0.862), 0.0),
    'Picking_Shelves': ('Picking_Shelves/base_visual.glb', (-0.457, -0.23, 0.457, 0.23, 1.85),
                        -math.pi / 2),
    'FireExtinguisher': ('FireExtinguisher/meshes/FireExtinguisher.glb',
                         (-0.11, -0.08, 0.11, 0.26, 0.61), 0.0),
    # Drawn only, in a sealed room: the boxes are here for completeness, never used.
    'first_aid_cot': ('first_aid_cot/meshes/cot.dae', (-1.19, -0.97, 1.28, 1.29, 0.77), 0.0),
    'task_lamp': ('task_lamp/meshes/task_lamp.obj', (-0.31, -0.26, 0.31, 0.26, 1.02), 0.0),
}


def model_yaw(name, heading):
    """Return the world yaw that points a model's front along a world heading (radians)."""
    return heading - FUEL[name][2]


def add_models(link, placed):
    """Add a box collision for each (name, x, y, yaw) Fuel model, in the world."""
    for name, x, y, yaw in placed:
        x0, y0, x1, y1, height = FUEL[name][1]
        c, s = math.cos(yaw), math.sin(yaw)
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        centre = np.array([x + c * mx - s * my, y + s * mx + c * my, height / 2])
        oriented_box(link, 'collision', centre, (x1 - x0, y1 - y0, height), yaw, WALL)


def add_solid_boxes(link, boxes):
    """Add a collision for each (x, y, z, size_x, size_y, size_z, yaw) box."""
    for x, y, z, sx, sy, sz, yaw in boxes:
        oriented_box(link, 'collision', np.array([x, y, z]), (sx, sy, sz), yaw, WALL)


def fuel_model(placed, root):
    """
    Return a static SDF model that draws each placed Fuel mesh.

    A placement is (name, x, y, yaw), or (name, x, y, yaw, z, scale) for a raised, scaled copy.
    """
    model = ET.Element('model', name='fuel_models')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='models')
    for k, (name, x, y, yaw, *extra) in enumerate(placed):
        z, scale = extra if extra else (0.0, 1.0)
        visual = ET.SubElement(link, 'visual', name=f'{name}_{k}')
        ET.SubElement(visual, 'pose').text = f'{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}'
        shape = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        ET.SubElement(shape, 'uri').text = (Path(root) / FUEL[name][0]).as_uri()
        if scale != 1.0:
            ET.SubElement(shape, 'scale').text = f'{scale} {scale} {scale}'
    return model


def add_edm(link, rect, front):
    """
    Add a wire-EDM machine in the style of a Makino U6, with its water tank and a console.

    The rectangle is 2.1 m along the wall (the machine and then the console) and as deep as
    the machine. The tank under the wire head is where the robot will reach samples, so its
    front stays clear. front is the world direction (an axis) the operator faces. The two
    collisions are plain boxes and are not drawn, so they cannot hide the meshes.
    """
    x0, y0, x1, y1 = rect
    front = np.asarray(front, float)
    centre = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
    half = np.array([(x1 - x0) / 2, (y1 - y0) / 2])
    depth = 2 * abs(front @ half)
    origin = centre - front * depth / 2

    def slab(along, d, z, name):
        low, high = _face(origin, front, along, d, z)
        box(link, 'visual', low, high, name)

    def solid(along, d, z):
        low, high = _face(origin, front, along, d, z)
        box(link, 'collision', low, high, WALL)

    solid((-1.05, .4), (0, depth), (0, 2.1))
    solid((.5, 1.05), (.45, .95), (0, 1.55))
    left, right = -1.05, .4
    # Cream cabinet with the tank bay cut into its front: floor, back and two side cheeks.
    slab((left, right), (0, depth), (0, .55), CREAM)
    slab((left, right), (0, .45), (.55, 1.0), CREAM)
    slab((left, left + .17), (.45, depth), (.55, 1.0), CREAM)
    slab((right - .2, right), (.45, depth), (.55, 1.0), CREAM)
    slab((left, right), (depth - .3, depth), (1.0, 1.35), CREAM)
    # Grey accent bands low on the front, and black feet.
    slab((left, right), (depth, depth + .008), (.12, .22), ACCENT)
    slab((left + .1, right - .1), (depth - .02, depth + .006), (.25, .5), ACCENT)
    slab((left, right), (0, depth), (0, .1), MACHINE_DARK)
    # Tank: stainless floor and walls around the water, open to the front.
    t0, t1, d0, d1, base, rim = left + .2, right - .22, .5, depth - .12, .55, .9
    slab((t0, t1), (d0, d1), (base, base + .03), CONDUIT)
    for along, d in (((t0, t0 + .03), (d0, d1)), ((t1 - .03, t1), (d0, d1)),
                     ((t0, t1), (d0, d0 + .03)), ((t0, t1), (d1 - .03, d1))):
        slab(along, d, (base, rim), CONDUIT)
    slab((t0 + .03, t1 - .03), (d0 + .03, d1 - .03), (base + .03, rim - .08), WATER)
    # Tall rear cabinet with its black louvre, then the head block with two windows.
    slab((left, right), (0, .6), (1.0, 2.0), CREAM)
    slab((left + .12, left + .5), (.6, .612), (1.1, 1.9), MACHINE_DARK)
    slab((-.6, .1), (.15, .95), (1.35, 2.1), CREAM)
    slab((-.5, -.2), (.95, .962), (1.5, 1.95), MACHINE_DARK)
    slab((-.12, .02), (.95, .962), (1.5, 1.95), MACHINE_DARK)
    slab((-.28, -.12), (.55, .7), (.9, 1.35), MACHINE_DARK)
    # The wire head hangs into the tank.
    slab((-.32, -.2), (.6, .72), (.85, 1.0), MACHINE_DARK)
    # Console: black stand, keyboard shelf, monitor on a post, and a blue-screen panel.
    slab((.55, 1.0), (.5, .9), (0, .85), MACHINE_DARK)
    slab((.5, 1.05), (.45, .95), (.85, .9), MACHINE_DARK)
    slab((.62, .92), (.5, .6), (.9, 1.0), PANEL_GREY)
    slab((.72, .76), (.62, .68), (.9, 1.2), MACHINE_DARK)
    slab((.55, 1.0), (.58, .66), (1.2, 1.6), MACHINE_DARK)
    slab((.58, .97), (.66, .672), (1.24, 1.56), SIGN)
    slab((.6, .95), (.88, .892), (.52, .8), SIGN)


def add_electrical_box(link, face, normal, z=1.2):
    """
    Add a wall-mounted electrical box with a metal conduit that runs down to the floor.

    face is the point on the wall face and normal points into the room. The box has a solid
    collision, so it takes up space in the map. The conduit is only a visual.
    """
    def slab(along, depth, zs, name, collide=False):
        low, high = _face(face, normal, along, depth, zs)
        box(link, 'visual', low, high, name)
        if collide:
            box(link, 'collision', low, high, WALL)

    slab((-.2, .2), (0, .15), (z, z + .5), PANEL_GREY, collide=True)
    slab((-.17, .17), (.15, .16), (z + .03, z + .47), PANEL_GREY)
    slab((-.17, .17), (.15, .1625), (z + .248, z + .252), MACHINE_DARK)
    slab((.12, .15), (.16, .175), (z + .2, z + .3), MACHINE_DARK)
    slab((-.15, -.07), (.16, .163), (z + .36, z + .43), HAZARD)
    # The conduit leaves the bottom of the box, drops to the floor and turns along the wall.
    normal = np.asarray(normal, float)
    tangent = np.array([-normal[1], normal[0]])
    point = np.asarray(face) + tangent * -.12 + normal * .04
    item = ET.SubElement(link, 'visual', name=CONDUIT)
    ET.SubElement(item, 'origin', xyz=f'{point[0]:.5f} {point[1]:.5f} {(z + .07) / 2:.5f}',
                  rpy='0 0 0')
    ET.SubElement(ET.SubElement(item, 'geometry'), 'cylinder', radius='0.02',
                  length=f'{z - .07:.4f}')
    for height in (.25, .6, .95):
        slab((-.15, -.09), (0, .065), (height - .012, height + .012), CONDUIT)
    slab((-.14, .05), (.02, .06), (.03, .07), CONDUIT)


def add_extinguisher_case(link, face, normal, width, z0, z1, depth, proud):
    """
    Add a glass-fronted extinguisher case set into a wall, standing proud of it.

    face is the plan point on the wall face and normal points into the room. The niche is cut
    by the caller; this adds the red frame and glass (the frame stands proud of the face),
    the red back plate and a small sign above. Only the part that sticks out is solid.
    """
    half = width / 2

    def slab(along, d, z, name):
        low, high = _face(face, normal, along, d, z)
        box(link, 'visual', low, high, name)

    bar = .03
    slab((-half - bar, -half), (0, proud), (z0 - bar, z1 + bar), FIRE_RED)
    slab((half, half + bar), (0, proud), (z0 - bar, z1 + bar), FIRE_RED)
    slab((-half, half), (0, proud), (z0 - bar, z0), FIRE_RED)
    slab((-half, half), (0, proud), (z1, z1 + bar), FIRE_RED)
    low, high = _face(face, normal, (-half - bar, half + bar), (0, proud), (z0 - bar, z1 + bar))
    box(link, 'collision', low, high, WALL)
    slab((-half, half), (proud - .012, proud - .004), (z0, z1), GLASS_NAME)
    slab((-half, half), (-depth, -depth + .004), (z0, z1), FIRE_RED)
    slab((-.16, .16), (0, .012), (z1 + bar + .08, z1 + bar + .24), FIRE_RED)
    slab((-.025, .025), (.012, .018), (z1 + bar + .11, z1 + bar + .21), SIGN_WHITE)
    slab((-.075, .075), (.012, .018), (z1 + bar + .15, z1 + bar + .17), SIGN_WHITE)
