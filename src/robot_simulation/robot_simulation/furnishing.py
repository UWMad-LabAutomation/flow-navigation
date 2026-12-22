# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Build visual-only materials-lab furniture from boxes, cylinders and spheres.

Every item is a list of primitives in the item's own frame. The origin is the footprint
centre on the floor, the item's length runs along x, and its front faces +y. Items are
visual only: the rooms they fill are sealed, so nothing needs to collide with them.
"""

import inspect
import math
import xml.etree.ElementTree as ET

import numpy as np

WHITE, LIGHT, GREY = (.9, .9, .88), (.78, .8, .82), (.5, .52, .55)
DARK, BLACK, STEEL = (.2, .21, .23), (.04, .04, .05), (.68, .7, .74)
BLUE, YELLOW, RED = (.15, .3, .55), (.85, .7, .1), (.65, .1, .1)
GREEN, TOP, SCREEN = (.12, .4, .22), (.07, .08, .09), (.1, .3, .5)


def box(size, pos, color, rpy=(0, 0, 0), **extra):
    """Return one box primitive."""
    return dict(shape='box', size=tuple(size), pos=tuple(pos), color=color, rpy=rpy, **extra)


def cylinder(radius, length, pos, color, rpy=(0, 0, 0), **extra):
    """Return one cylinder primitive, axis along z unless rotated."""
    return dict(shape='cylinder', size=(radius, length), pos=tuple(pos), color=color, rpy=rpy,
                **extra)


def sphere(radius, pos, color, **extra):
    """Return one sphere primitive."""
    return dict(shape='sphere', size=(radius,), pos=tuple(pos), color=color, rpy=(0, 0, 0),
                **extra)


def shifted(items, dx=0.0, dy=0.0, dz=0.0, yaw=0.0):
    """Move primitives, optionally turning them about the vertical axis first."""
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for item in items:
        x, y, z = item['pos']
        moved = dict(item)
        moved['pos'] = (c * x - s * y + dx, s * x + c * y + dy, z + dz)
        r, p, w = item['rpy']
        moved['rpy'] = (r, p, w + yaw)
        out.append(moved)
    return out


def bench(length=2.0, depth=0.75, top=TOP):
    """Build a lab bench: resin top on a cabinet with drawer and door lines."""
    parts = [box((length, depth, .04), (0, 0, .88), top),
             box((length - .04, depth - .06, .74), (0, 0, .49), WHITE),
             box((length - .1, depth - .16, .1), (0, 0, .05), DARK)]
    for i in range(1, int(length / .5)):
        x = -length / 2 + i * length / int(length / .5)
        parts.append(box((.012, .006, .66), (x, depth / 2 - .03 + .003, .49), GREY))
    return parts


def sink_counter(length=1.6):
    """Build a bench with a steel basin and a tap."""
    return bench(length) + [box((.5, .38, .015), (0, 0, .905), STEEL),
                            cylinder(.014, .3, (0, -.2, 1.05), STEEL),
                            box((.02, .16, .02), (0, -.12, 1.19), STEEL)]


def stool():
    """Build a round lab stool."""
    return [cylinder(.17, .05, (0, 0, .66), DARK), cylinder(.025, .6, (0, 0, .33), STEEL),
            cylinder(.25, .03, (0, 0, .02), DARK)]


def chair():
    """Build an office chair."""
    return [box((.45, .45, .06), (0, 0, .48), DARK), box((.45, .05, .5), (0, -.22, .78), DARK),
            cylinder(.03, .45, (0, 0, .25), STEEL), cylinder(.28, .04, (0, 0, .03), DARK)]


def monitor():
    """Build a flat monitor on a stand, with its front toward +y."""
    return [box((.55, .035, .33), (0, 0, .3), BLACK), box((.5, .006, .28), (0, .019, .3), SCREEN,
                                                          emissive=(.1, .25, .45)),
            box((.07, .1, .13), (0, -.02, .065), DARK)]


def computer_desk(length=1.8):
    """Build a desk with a monitor, keyboard and tower."""
    desk = [box((length, .75, .04), (0, 0, .73), LIGHT),
            box((.04, .7, .71), (-length / 2 + .03, 0, .355), GREY),
            box((.04, .7, .71), (length / 2 - .03, 0, .355), GREY),
            box((.2, .45, .42), (length / 2 - .2, 0, .23), DARK),
            box((.42, .15, .02), (-.3, .17, .76), DARK)]
    return desk + shifted(monitor(), -.3, -.05, .75)


def microscope():
    """Build an optical microscope."""
    return [box((.22, .28, .04), (0, 0, .02), WHITE), box((.06, .06, .34), (0, -.09, .21), WHITE),
            box((.09, .12, .1), (0, -.03, .4), WHITE), box((.18, .18, .015), (0, .03, .16), DARK),
            cylinder(.02, .1, (0, .03, .3), STEEL),
            cylinder(.018, .14, (-.03, .04, .5), BLACK, (math.radians(-35), 0, 0)),
            cylinder(.018, .14, (.03, .04, .5), BLACK, (math.radians(-35), 0, 0))]


def polisher():
    """Build a grinding and polishing wheel."""
    return [box((.45, .45, .18), (0, 0, .09), GREY), cylinder(.19, .03, (0, 0, .2), STEEL),
            cylinder(.21, .06, (0, 0, .2), DARK),
            cylinder(.19, .005, (0, 0, .225), (.7, .72, .76))]


def fume_hood(width=1.5):
    """Build a ducted fume hood with a glass sash."""
    w = width
    return [box((w, .85, .9), (0, 0, .45), WHITE), box((w, .85, .03), (0, 0, .915), TOP),
            box((w, .04, 1.4), (0, -.4, 1.6), LIGHT), box((.04, .8, 1.4), (-w / 2 + .02, 0, 1.6),
                                                          LIGHT),
            box((.04, .8, 1.4), (w / 2 - .02, 0, 1.6), LIGHT), box((w, .85, .06), (0, 0, 2.33),
                                                                   LIGHT),
            box((w - .08, .02, .9), (0, .4, 1.55), (.6, .75, .85), transparency=.65),
            cylinder(.15, .64, (0, -.3, 2.68), STEEL)]


def tall_cabinet(width=.9, depth=.5, height=1.9, color=LIGHT):
    """Build a storage cabinet with two doors and handles."""
    return [box((width, depth, height), (0, 0, height / 2), color),
            box((.01, .006, height - .1), (0, depth / 2 + .002, height / 2), GREY),
            box((.02, .03, .2), (-.04, depth / 2 + .015, height / 2), STEEL),
            box((.02, .03, .2), (.04, depth / 2 + .015, height / 2), STEEL)]


def shelf_unit(width=1.0, depth=.4, height=1.9):
    """Build open steel shelving loaded with sample boxes."""
    xs, ys = (-width / 2 + .015, width / 2 - .015), (-depth / 2 + .015, depth / 2 - .015)
    parts = [box((.03, .03, height), (x, y, height / 2), STEEL) for x in xs for y in ys]
    colors = [(.8, .8, .75), (.25, .4, .6), (.7, .35, .25), (.35, .55, .4)]
    for level, z in enumerate((.1, .5, .9, 1.3, 1.7)):
        parts.append(box((width, depth, .02), (0, 0, z), STEEL))
        for k in range(3):
            if (level + k) % 4 != 3:
                parts.append(box((.22, depth - .1, .16), (-width / 3 + k * width / 3, 0, z + .09),
                                 colors[(level + k) % 4]))
    return parts


def gas_cylinder(color=GREEN):
    """Build a compressed gas cylinder with a valve."""
    return [cylinder(.11, 1.28, (0, 0, .64), color), sphere(.11, (0, 0, 1.28), color),
            cylinder(.025, .14, (0, 0, 1.42), STEEL), box((.08, .02, .02), (0, 0, 1.48), STEEL)]


def box_furnace():
    """Build a floor-standing box furnace with a controller."""
    return [box((.9, .75, 1.1), (0, 0, .55), (.3, .3, .33)),
            box((.6, .02, .5), (0, .385, .65), (.12, .12, .13)),
            box((.4, .02, .1), (0, .385, .98), BLACK),
            box((.1, .03, .05), (-.1, .395, .98), GREEN, emissive=(.1, .5, .15)),
            cylinder(.12, .25, (0, -.1, 1.22), STEEL)]


def tube_furnace():
    """Build a horizontal tube furnace sitting on a bench."""
    return [box((.9, .32, .3), (0, 0, .15), (.3, .3, .33)),
            cylinder(.05, 1.2, (0, 0, .3), (.8, .8, .85), (0, math.pi / 2, 0)),
            box((.3, .25, .3), (.7, 0, .15), DARK),
            box((.2, .02, .1), (.7, .13, .2), GREEN, emissive=(.1, .5, .15))]


def utm():
    """Build a universal testing machine with its two-column load frame."""
    return [box((.9, .6, .35), (0, 0, .175), BLUE),
            cylinder(.03, 1.5, (-.33, -.08, 1.1), STEEL),
            cylinder(.03, 1.5, (.33, -.08, 1.1), STEEL),
            box((.9, .45, .14), (0, -.08, 1.9), BLUE),
            box((.7, .3, .12), (0, -.08, 1.05), GREY), cylinder(.04, .3, (0, -.08, 1.65), STEEL),
            cylinder(.04, .35, (0, -.08, .45), STEEL), box((.35, .3, 1.0), (.75, .0, .5), DARK),
            box((.25, .02, .15), (.75, .16, .85), SCREEN, emissive=(.1, .25, .45))]


def glovebox(length=2.0):
    """Build an argon glovebox with gloves and an antechamber."""
    return [box((length, .85, .08), (0, 0, .9), STEEL),
            box((length, .85, 1.5), (0, 0, 1.69), STEEL),
            box((.08, .8, .9), (-length / 2 + .1, 0, .45), DARK),
            box((.08, .8, .9), (length / 2 - .1, 0, .45), DARK),
            box((length - .3, .02, .7), (0, .44, 1.8), (.3, .45, .55), transparency=.5),
            cylinder(.07, .12, (-.3, .45, 1.55), BLACK, (math.pi / 2, 0, 0)),
            cylinder(.07, .12, (.3, .45, 1.55), BLACK, (math.pi / 2, 0, 0)),
            cylinder(.18, .7, (length / 2 + .35, 0, 1.4), STEEL, (0, math.pi / 2, 0))]


def whiteboard(width=1.6):
    """Build a wall-mounted whiteboard with a tray."""
    return [box((width, .03, 1.0), (0, 0, 1.55), (.95, .95, .95)),
            box((width + .04, .035, .02), (0, 0, 1.05), STEEL)]


def bin_():
    """Build a waste bin."""
    return [cylinder(.17, .5, (0, 0, .25), (.15, .2, .4))]


def ball_mill():
    """Build a benchtop planetary ball mill."""
    return [box((.5, .4, .35), (0, 0, .175), (.75, .75, .78)),
            cylinder(.09, .28, (-.1, 0, .49), STEEL), cylinder(.09, .28, (.1, 0, .49), STEEL),
            box((.2, .02, .1), (0, .21, .25), SCREEN, emissive=(.1, .25, .45))]


def hardness_tester():
    """Build a benchtop hardness tester."""
    return [box((.3, .3, .06), (0, 0, .03), GREY), box((.1, .08, .5), (0, -.1, .3), GREY),
            box((.2, .15, .1), (0, -.0, .5), GREY), cylinder(.02, .15, (0, .0, .38), STEEL)]


OLIVE, RUST, CREAM = (.32, .38, .30), (.45, .25, .15), (.78, .74, .62)


def lathe(length=1.05):
    """Build an old bench lathe on two cabinet legs."""
    return [box((.3, .4, .75), (-length / 2 + .15, 0, .375), OLIVE),
            box((.3, .4, .75), (length / 2 - .15, 0, .375), OLIVE),
            box((length, .4, .12), (0, 0, .81), DARK),
            box((.3, .36, .32), (-length / 2 + .2, 0, 1.03), OLIVE),
            cylinder(.09, .06, (-length / 2 + .4, 0, 1.05), STEEL, (0, math.pi / 2, 0)),
            box((.14, .3, .12), (.05, 0, .93), GREY), box((.12, .12, .2), (.05, 0, 1.05), STEEL),
            box((.2, .22, .22), (length / 2 - .2, 0, 1.0), OLIVE),
            cylinder(.015, .35, (-.1, .21, .92), STEEL, (0, math.pi / 2, 0))]


def drill_press():
    """Build a floor-standing drill press."""
    return [box((.42, .32, .05), (0, 0, .025), DARK), cylinder(.035, 1.5, (0, -.08, .8), STEEL),
            box((.3, .3, .03), (0, .05, .8), GREY), box((.26, .22, .22), (0, 0, 1.45), OLIVE),
            cylinder(.07, .25, (0, -.02, 1.67), DARK),
            cylinder(.015, .3, (.2, .02, 1.4), STEEL, (0, math.pi / 2, 0)),
            cylinder(.02, .22, (0, .13, 1.2), STEEL)]


def bandsaw():
    """Build a vertical bandsaw on a cabinet stand."""
    return [box((.5, .4, .7), (0, 0, .35), RUST), box((.12, .3, 1.0), (-.16, -.04, 1.2), RUST),
            cylinder(.22, .05, (0, -.04, 1.55), DARK, (math.pi / 2, 0, 0)),
            cylinder(.22, .05, (0, -.04, .95), DARK, (math.pi / 2, 0, 0)),
            box((.5, .3, .03), (0, .02, .72), STEEL)]


def milling_machine():
    """Build a knee-type vertical milling machine."""
    return [box((.8, .6, .18), (0, 0, .09), OLIVE), box((.3, .3, 1.5), (0, -.14, .93), OLIVE),
            box((.5, .4, .3), (0, 0, .35), OLIVE), box((.7, .28, .08), (0, .05, .55), GREY),
            box((.42, .4, .3), (0, -.04, 1.5), OLIVE), cylinder(.05, .3, (0, .05, 1.25), STEEL),
            cylinder(.12, .03, (.4, .0, .45), DARK, (0, math.pi / 2, 0))]


def tool_chest():
    """Build a red roll-around tool chest."""
    parts = [box((.7, .45, 1.0), (0, 0, .5), RED)]
    parts += [box((.6, .02, .02), (0, .23, .15 + k * .2), DARK) for k in range(4)]
    return parts + [box((.04, .03, .04), (.2, .24, .25 + k * .2), STEEL) for k in range(4)]


def grinder_stand():
    """Build a pedestal bench grinder."""
    return [box((.35, .35, .03), (0, 0, .015), DARK), cylinder(.08, .88, (0, 0, .45), GREY),
            box((.36, .16, .18), (0, 0, .97), OLIVE),
            cylinder(.1, .04, (-.2, 0, .97), STEEL, (0, math.pi / 2, 0)),
            cylinder(.1, .04, (.2, 0, .97), STEEL, (0, math.pi / 2, 0))]


def welding_cart():
    """Build a welder on a cart with a gas bottle."""
    return [box((.5, .35, .5), (0, 0, .4), RUST), cylinder(.07, .9, (-.08, -.2, .75), GREEN),
            cylinder(.08, .04, (-.2, .18, .08), DARK, (0, math.pi / 2, 0)),
            cylinder(.08, .04, (.2, .18, .08), DARK, (0, math.pi / 2, 0)),
            box((.12, .02, .1), (.1, .18, .5), BLACK)]


LIBRARY = {
    'bench': bench, 'sink_counter': sink_counter, 'stool': stool, 'chair': chair,
    'computer_desk': computer_desk, 'microscope': microscope, 'polisher': polisher,
    'fume_hood': fume_hood, 'tall_cabinet': tall_cabinet, 'shelf_unit': shelf_unit,
    'gas_cylinder': gas_cylinder, 'box_furnace': box_furnace, 'tube_furnace': tube_furnace,
    'utm': utm, 'glovebox': glovebox, 'whiteboard': whiteboard, 'bin': bin_,
    'ball_mill': ball_mill, 'hardness_tester': hardness_tester, 'monitor': monitor,
    'lathe': lathe, 'drill_press': drill_press, 'bandsaw': bandsaw,
    'milling_machine': milling_machine, 'tool_chest': tool_chest,
    'grinder_stand': grinder_stand, 'welding_cart': welding_cart,
}
COLOURS = {'green': GREEN, 'yellow': YELLOW, 'red': RED, 'blue': BLUE, 'steel': STEEL}


def make_item(spec):
    """Build the primitives of one placement, with its on-top items, in the item's frame."""
    builder = LIBRARY[spec['type']]
    accepted = inspect.signature(builder).parameters
    args = {k: (COLOURS[v] if k == 'color' else v) for k, v in spec.items() if k in accepted}
    parts = builder(**args)
    for top in spec.get('on', []):
        parts += shifted(make_item(top), top['at'][0], top['at'][1], top.get('z', .9),
                         math.radians(top.get('turn', 0)))
    return parts


def _rotation(rpy):
    """Return the rotation matrix for SDF roll, pitch, yaw (fixed axes, yaw last)."""
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def footprint(parts):
    """Return the item's floor outline as (x0, y0, x1, y1) in its own frame."""
    low, high = np.full(2, np.inf), np.full(2, -np.inf)
    for part in parts:
        if part['shape'] == 'box':
            half = np.array(part['size']) / 2
        elif part['shape'] == 'cylinder':
            half = np.array([part['size'][0], part['size'][0], part['size'][1] / 2])
        else:
            half = np.full(3, part['size'][0])
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        world = (corners * half) @ _rotation(part['rpy']).T + part['pos']
        low, high = np.minimum(low, world[:, :2].min(0)), np.maximum(high, world[:, :2].max(0))
    return (*low, *high)


def top_of(parts):
    """Return the height of the highest point of a list of primitives."""
    top = 0.0
    for part in parts:
        z = part['pos'][2]
        vertical = _rotation(part['rpy'])[2]
        if part['shape'] == 'box':
            extent = abs(vertical) @ part['size'] / 2
        elif part['shape'] == 'cylinder':
            radius, length = part['size']
            extent = radius * math.hypot(*vertical[:2]) + abs(vertical[2]) * length / 2
        else:
            extent = part['size'][0]
        top = max(top, z + extent)
    return top


def _material(visual, color, emissive=None, transparency=None):
    """Attach a plain colour to a visual."""
    material = ET.SubElement(visual, 'material')
    text = ' '.join(f'{c:.3f}' for c in color) + ' 1'
    ET.SubElement(material, 'ambient').text = text
    ET.SubElement(material, 'diffuse').text = text
    ET.SubElement(material, 'specular').text = '0.15 0.15 0.15 1'
    if emissive:
        ET.SubElement(material, 'emissive').text = ' '.join(map(str, emissive)) + ' 1'
    if transparency:
        ET.SubElement(visual, 'transparency').text = str(transparency)


def furnishing_model(placed):
    """
    Return a static SDF model holding every placed primitive as a visual.

    placed is a list of (x, y, yaw, parts): the item's footprint centre in the world, its
    heading and its primitives.
    """
    model = ET.Element('model', name='lab_furnishings')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='items')
    for index, (x, y, yaw, parts) in enumerate(placed):
        c, s = math.cos(yaw), math.sin(yaw)
        for n, part in enumerate(parts):
            px, py, pz = part['pos']
            r, p, w = part['rpy']
            visual = ET.SubElement(link, 'visual', name=f'item_{index}_{n}')
            ET.SubElement(visual, 'pose').text = (
                f'{x + c * px - s * py:.4f} {y + s * px + c * py:.4f} {pz:.4f} '
                f'{r:.4f} {p:.4f} {w + yaw:.4f}')
            shape = ET.SubElement(ET.SubElement(visual, 'geometry'), part['shape'])
            if part['shape'] == 'box':
                ET.SubElement(shape, 'size').text = ' '.join(f'{v:.4f}' for v in part['size'])
            else:
                ET.SubElement(shape, 'radius').text = f"{part['size'][0]:.4f}"
                if part['shape'] == 'cylinder':
                    ET.SubElement(shape, 'length').text = f"{part['size'][1]:.4f}"
            _material(visual, part['color'], part.get('emissive'), part.get('transparency'))
    return model
