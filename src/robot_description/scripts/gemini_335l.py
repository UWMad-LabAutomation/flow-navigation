# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Generate the original, visual-only Gemini 335L mesh for Gazebo and RViz.

Dimensions in mm, optical face toward +X. Orbbec Gemini 330 series datasheet
v1.6, table 3-2-2, p.14 supplies the envelope, apertures and mount spacing.
Bevels, optics, ports and finish are illustrative. This is not a TF model.
"""

from collections import defaultdict
from math import cos, hypot, pi, sin
import sys
import xml.etree.ElementTree as ET


# Diffuse RGB, specular strength and gloss exponent.
FINISH = {
    'graphite': (.155, .158, .170, .38, 35),
    'rubber': (.055, .060, .066, .08, 19),
    'rim': (.29, .30, .32, .68, 62),
    'glass': (.010, .013, .021, .42, 88),
    'barrel': (.098, .115, .141, .54, 45),
    'coating': (.038, .116, .223, .64, 80),
    'lens': (.012, .034, .084, .78, 95),
    'chrome': (.49, .54, .59, .75, 82),
    'glint': (.53, .78, .92, .85, 96),
}
faces = defaultdict(list)


def shell(finish, rings, *, y=0, z=0, direction='front', steps=8):
    """Loft rounded outlines. A ring gives X, half width, half height and radius."""
    def vertex(x, v, w):
        if direction == 'rear':
            return -x, y-v, z+w
        if direction == 'bottom':
            return z+w, y+v, -x
        return x, y+v, z+w

    last = None
    triangles = faces[finish]
    for x, width, height, radius in rings:
        loop = []
        for i, (a, b) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            for j in range(steps+1):
                theta = (i+j/steps)*pi/2
                p = vertex(x, a*(width-radius)+radius*cos(theta),
                           b*(height-radius)+radius*sin(theta))
                if not loop or any(abs(s-t) > 1e-8 for s, t in zip(loop[-1], p)):
                    loop.append(p)
        if all(abs(s-t) < 1e-8 for s, t in zip(loop[0], loop[-1])):
            loop.pop()
        if last is None:
            triangles.extend((vertex(x, 0, 0), loop[i], loop[i-1]) for i in range(len(loop)))
        else:
            assert len(loop) == len(last)
            for i in range(len(loop)):
                triangles.extend(((last[i-1], last[i], loop[i]),
                                  (last[i-1], loop[i], loop[i-1])))
        last = loop
    triangles.extend((vertex(x, 0, 0), last[i-1], last[i]) for i in range(len(last)))


def disk(finish, x, y, z, r, direction='front'):
    """Add a circular insert with a machined edge."""
    shell(finish, [(x-.16, r, r, r), (x, .95*r, .95*r, .95*r)],
          y=y, z=z, direction=direction)


def camera():
    """Build the housing, front optics, heatsink and mounting details."""
    shell('graphite', [(-11.8, 55.0, 12.8, 5.5), (-10, 55.7, 14.1, 6.5),
                       (-4.0, 56., 14.5, 7.5)])
    shell('rubber', [(-4.1, 60, 13, 12), (-3.6, 60, 13, 12)])
    shell('graphite', [(-3.6, 61, 13.7, 13.7), (-2.6, 62, 14.5, 14.5),
                       (4.8, 62, 14.5, 14.5), (8.5, 61.6, 14.1, 14.1),
                       (11.3, 60.3, 12.8, 12.8)], steps=14)
    shell('rim', [(11.25, 59.4, 12, 12), (11.88, 59.2, 11.8, 11.8)], steps=14)
    shell('rubber', [(11.85, 58.9, 11.5, 11.5), (12.30, 58.7, 11.3, 11.3)], steps=14)
    shell('glass', [(12.25, 57.8, 10.4, 10.4), (12.55, 57.55, 10.15, 10.15)], steps=14)
    # The two outer IR cameras are 95 mm apart. Central apertures have
    # distinct coatings, a narrow status window and a small highlight.
    for y, radius in [(-47.5, 6.), (0., 3.385), (23.75, 6.), (47.5, 6.)]:
        ir = abs(y) == 47.5
        disk('rubber' if ir else 'rim', 12.68, y, 0, radius)
        disk('glass' if ir else 'rubber', 12.79, y, 0, radius*.91)
        disk('barrel' if ir else 'chrome', 12.89, y, 0, radius*.77)
        disk('lens' if ir else 'graphite', 12.96, y, 0, radius*.71)
        disk('coating' if ir else 'barrel', 13.04, y, 0, radius*.59)
        disk('lens', 13.12, y, 0, radius*.52)
        disk('glass', 13.22, y, 0, radius*.35)
        disk('coating', 13.32, y-.22*radius, .23*radius, radius*.118)
        disk('coating' if ir else 'glint', 13.41, y-.24*radius, .26*radius, radius*.077)
        disk('glint', 13.50, y-.19*radius, .29*radius, radius*.044)
        disk('coating', 13.48, y+.24*radius, -.29*radius, radius*.056)
    shell('barrel', [(12.5, 1.30, 2.35, 1.25), (12.7, 1.30, 2.35, 1.25)], y=-8.5)
    disk('rim', 12.81, -8.5, .75, .67)
    disk('glass', 12.81, -8.5, -.88, .72)
    for i in range(-12, 13):
        shell('graphite', [(11.7, 1.16, 10.8, .7), (13.2, 1., 10.5, .7),
                           (13.5, .73, 10.23, .48)], y=3.55*i, direction='rear', steps=2)
    for y in (-47.5, 47.5):
        disk('rim', 12., y, 0, 3.7, 'rear')
        disk('rubber', 12.15, y, 0, 2., 'rear')
    disk('rim', 14.34, 0, -4., 4., 'bottom')
    disk('rubber', 14.48, 0, -4., 3.15, 'bottom')
    for y in (-44., -29.):
        disk('rubber', 14.4, y, -5., 1., 'bottom')
    for material, x, w, h in [('rim', 14.38, 4.9, 1.9), ('glass', 14.5, 4.45, 1.45)]:
        shell(material, [(x-.3, w, h, h), (x, w, h, h)], y=-36.5, z=-5., direction='bottom')


def normal(triangle):
    """Compute a unit normal for Gazebo's material shader."""
    a, b, c = triangle
    x, y, z = (v-u for v, u in zip(b, a))
    i, j, k = (v-u for v, u in zip(c, a))
    n = (y*k-z*j, z*i-x*k, x*j-y*i)
    length = hypot(*n)
    return tuple(round(v/length, 7) for v in n)


def write(path):
    """Write a self-contained COLLADA asset with one submesh per finish."""
    add = ET.SubElement
    doc = ET.Element('COLLADA', xmlns='http://www.collada.org/2005/11/COLLADASchema',
                     version='1.4.1')
    asset = add(doc, 'asset')
    for field in ('created', 'modified'):
        add(asset, field).text = '2026-12-23T00:00:00Z'
    add(asset, 'unit', name='meter', meter='1')
    add(asset, 'up_axis').text = 'Z_UP'
    effects = add(doc, 'library_effects')
    materials = add(doc, 'library_materials')
    geometry = add(doc, 'library_geometries')
    scene = add(add(doc, 'library_visual_scenes'), 'visual_scene', id='Gemini')
    for name, triangles in faces.items():
        r, g, b, spec, gloss = FINISH[name]
        profile = add(add(effects, 'effect', id=name+'-fx'), 'profile_COMMON')
        shader = add(add(profile, 'technique', sid='common'), 'phong')
        for tag, color in [('ambient', (r, g, b)), ('diffuse', (r, g, b)),
                           ('specular', (spec,)*3)]:
            add(add(shader, tag), 'color').text = ' '.join(map(str, (*color, 1)))
        add(add(shader, 'shininess'), 'float').text = str(gloss)
        add(add(materials, 'material', id=name), 'instance_effect', url='#'+name+'-fx')
        mesh = add(add(geometry, 'geometry', id=name+'-mesh', name=name), 'mesh')
        coords, normals, indices = {}, {}, []
        for tri in triangles:
            index = normals.setdefault(normal(tri), len(normals))
            for v in tri:
                indices.extend((coords.setdefault(v, len(coords)), index))
        for suffix, values, scale in [('-pos', coords, .001), ('-normal', normals, 1.)]:
            key = name+suffix
            src = add(mesh, 'source', id=key)
            arr = add(src, 'float_array', id=key+'-array', count=str(3*len(values)))
            arr.text = ' '.join(f'{v*scale:.9g}' for p in values for v in p)
            acc = add(add(src, 'technique_common'), 'accessor', source='#'+key+'-array',
                      count=str(len(values)), stride='3')
            for axis in 'XYZ':
                add(acc, 'param', name=axis, type='float')
        vertices = add(mesh, 'vertices', id=name+'-v')
        add(vertices, 'input', semantic='POSITION', source='#'+name+'-pos')
        tris = add(mesh, 'triangles', count=str(len(triangles)), material=name)
        add(tris, 'input', semantic='VERTEX', source='#'+name+'-v', offset='0')
        add(tris, 'input', semantic='NORMAL', source='#'+name+'-normal', offset='1')
        add(tris, 'p').text = ' '.join(map(str, indices))
        item = add(add(scene, 'node', id=name+'-node'), 'instance_geometry', url='#'+name+'-mesh')
        bind = add(add(item, 'bind_material'), 'technique_common')
        add(bind, 'instance_material', symbol=name, target='#'+name)
    add(add(doc, 'scene'), 'instance_visual_scene', url='#Gemini')
    ET.ElementTree(doc).write(path, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    camera()
    write(sys.argv[1])
