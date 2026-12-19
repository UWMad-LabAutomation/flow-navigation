#!/usr/bin/env python3
"""Build the fixed navigation model locally from read-only, pinned lab-twin assets."""

import argparse
import base64
import hashlib
import itertools
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


REVISION = '2ab0d5c2b5cf89a2654a287fc14be7c97a198efb'
DEST = Path(__file__).resolve().parents[1] / 'urdf/lab_twin'
URDF = 'linearbot_dual_yam/linearbot_dual_yam.urdf'
ARM_BASE_SPAN = 0.76
RAIL_BOTTOM = 0.88
STL_RECORD = '(3,)<f4,(3,3)<f4,<u2'


def github(path):
    return subprocess.check_output([
        'gh', 'api', 'repos/UWMad-LabAutomation/lab-twin/' + path])


def download():
    """Check each file against the pinned Git tree before using it."""
    tree = json.loads(github(f'git/trees/{REVISION}?recursive=1'))
    blobs = {item['path']: item['sha'] for item in tree['tree'] if item['type'] == 'blob'}

    def fetch(name):
        key = 'robots/' + name
        target = DEST / name
        expected = blobs[key]

        def valid(data):
            return hashlib.sha1(f'blob {len(data)}\0'.encode() + data).hexdigest() == expected

        if target.exists():
            if not valid(target.read_bytes()):
                raise ValueError(f'Local file differs from lab-twin: {target}')
            return
        data = base64.b64decode(json.loads(github(f'git/blobs/{expected}'))['content'])
        if not valid(data):
            raise ValueError(f'Incomplete download: {key}')
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)

    fetch(URDF)
    for item in ET.parse(DEST / URDF).iter('mesh'):
        fetch(item.attrib['filename'].removeprefix('../'))
    for name in ('d405/LICENSE.i2rt', 'd405/LICENSE.menagerie'):
        fetch(name)


def vector(text):
    return np.fromstring(text, sep=' ')


def fmt(values):
    return ' '.join(f'{v:.10g}' for v in values)


def transform(element):
    origin = element.find('origin')
    matrix = np.eye(4)
    if origin is not None:
        matrix[:3, 3] = vector(origin.get('xyz'))
        matrix[:3, :3] = Rotation.from_euler('xyz', vector(origin.get('rpy'))).as_matrix()
    return matrix


def travel_poses(robot, manipulation=False, info=None):
    """Resolve URDF origins in its centered, ground-level root frame.

    ``info`` receives ``extension``, the lift position (metres from the lower
    limit) at which the exported links are posed.
    """
    poses = {'root': np.eye(4)}
    info = {} if info is None else info
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}

    def resolve(name):
        if name not in poses:
            joint = joints[name]
            pose = resolve(joint.find('parent').get('link')) @ transform(joint)
            # The holder STL has a nonzero origin. Measure its lowest vertex
            # in the root frame before applying the prismatic joint extension.
            key = joint.get('name')
            if key == 'linear_rail' and not manipulation:
                pose[2, 3] += .75
                info['extension'] = .75
            elif key == 'linear_rail':
                visual = robot.find(f"link[@name='{name}']/visual")
                frame = pose @ transform(visual)
                geometry = ET.fromstring(ET.tostring(visual.find('geometry')))
                points = vertices(geometry, name, frame)
                extension = RAIL_BOTTOM - (points @ frame[2, :3] + frame[2, 3]).min()
                if not 0 <= extension <= 1:
                    raise ValueError('Rail height outside lift travel')
                pose[2, 3] += extension
                info['extension'] = float(extension)
            if not manipulation and key in ('left_joint4', 'right_joint4'):
                axis = vector(joint.find('axis').get('xyz'))
                pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(axis * np.pi / 2).as_matrix()
            if manipulation and key in ('left_joint2', 'right_joint2',
                                         'left_joint3', 'right_joint3'):
                axis = vector(joint.find('axis').get('xyz'))
                angle = np.pi / 2 if joint.get('name').endswith('2') else float(
                    joint.find('limit').get('upper'))
                pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(axis * angle).as_matrix()
            poses[name] = pose
        return poses[name]

    for name in joints:
        resolve(name)
    return poses


def fit_base_plate(name, pose, triangles):
    """Shorten just the outboard flange in a private, generated mesh copy."""
    side = 1 if name == 'left_base' else -1
    # In the pinned geometry the motor housing ends inside |Y| = 0.34 m.
    # Compress only the plate beyond it, keeping its inboard end, housing
    # and every joint and visual transform fixed. Dimensions are in metres.
    fixed_edge = 0.34
    rotation = pose[:3, :3]
    xyz = triangles['f1'].reshape(-1, 3).astype(float)
    outward = side * (xyz @ rotation[1] + pose[1, 3])
    outer = outward.max()
    target = ARM_BASE_SPAN / 2 - 1e-7  # Keep float32 STL rounding inside the envelope.
    if not fixed_edge < target < outer:
        raise ValueError(f'Unexpected {name} flange bounds: {outer}')
    fraction = np.maximum(outward - fixed_edge, 0) / (outer - fixed_edge)
    xyz += (side * (target - outer) * fraction[:, None]) * rotation[1]
    faces = triangles['f1']
    faces[:] = xyz.reshape(faces.shape)
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    triangles['f0'] = normals / np.where(lengths > 0, lengths, 1)
    path = f'travel_{name}.stl'
    with (DEST / path).open('wb') as stream:
        stream.write(b'FLOW local arm base'.ljust(80, b' '))
        stream.write(len(triangles).to_bytes(4, 'little'))
        triangles.tofile(stream)
    return path


def vertices(geometry, name, pose):
    mesh = geometry.find('mesh')
    if mesh is None:
        half = vector(geometry.find('box').get('size')) / 2
        return np.array(list(itertools.product((-1, 1), repeat=3))) * half
    path = mesh.get('filename').removeprefix('../')
    # Binary STL records contain a normal, three vertices and an attribute.
    triangles = np.fromfile(DEST / path, dtype=STL_RECORD, offset=84)
    if name in ('left_base', 'right_base'):
        if path != 'yam_pro/meshes/base.stl' or mesh.get('scale', '1 1 1') != '1 1 1':
            raise ValueError(f'Unexpected source mesh for {name}')
        path = fit_base_plate(name, pose, triangles)
    mesh.set('filename', 'package://robot_description/urdf/lab_twin/' + path)
    return triangles['f1'].reshape(-1, 3) * vector(mesh.get('scale', '1 1 1'))


def descendants(robot, root):
    """Name ``root`` and every link below it in the URDF tree."""
    children = {}
    for joint in robot.findall('joint'):
        children.setdefault(joint.find('parent').get('link'), []).append(
            joint.find('child').get('link'))
    found, pending = [], [root]
    while pending:
        found.append(pending.pop())
        pending.extend(children.get(found[-1], []))
    return set(found)


def composite_inertia(robot, poses, names):
    """Combine the exported link inertias about their centre of mass in the root frame."""
    items = []
    for link in robot.findall('link'):
        inertial = link.find('inertial')
        if link.get('name') not in names or inertial is None:
            continue
        mass = float(inertial.find('mass').get('value'))
        frame = poses[link.get('name')] @ transform(inertial)
        values = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        tensor = np.array([[values['ixx'], values['ixy'], values['ixz']],
                           [values['ixy'], values['iyy'], values['iyz']],
                           [values['ixz'], values['iyz'], values['izz']]])
        items.append((mass, frame[:3, 3], frame[:3, :3] @ tensor @ frame[:3, :3].T))
    total = sum(m for m, _, _ in items)
    center = sum(m * c for m, c, _ in items) / total
    inertia = np.zeros((3, 3))
    for mass, position, tensor in items:
        offset = position - center
        inertia += tensor + mass * (offset @ offset * np.eye(3) - np.outer(offset, offset))
    return total, center, inertia


def generate(manipulation=False):
    """Bake visuals into base_link and bound each part with a low-cost box.

    Parts carried by the vertical rail go into ``lab_carriage`` with the same
    root-frame poses, so the generated travel/manipulation geometry is unchanged.
    """
    robot = ET.parse(DEST / URDF)
    info = {}
    poses = travel_poses(robot, manipulation, info)
    moving = descendants(robot, 'linear_lift_holder')
    limit = robot.find("joint[@name='linear_rail']/limit")
    stroke = float(limit.get('upper')) - float(limit.get('lower'))
    mass, center, inertia = composite_inertia(robot, poses, moving)
    model = ET.Element('robot', {'xmlns:xacro': 'http://www.ros.org/wiki/xacro'})
    ET.SubElement(model, 'xacro:property', name='has_lab_twin', value='true')
    for key, value in (
            ('rail_stroke', stroke), ('rail_position', info['extension']),
            ('rail_mass', mass), ('rail_com', fmt(center)),
            ('rail_ixx', inertia[0, 0]), ('rail_iyy', inertia[1, 1]),
            ('rail_izz', inertia[2, 2]), ('rail_ixy', inertia[0, 1]),
            ('rail_ixz', inertia[0, 2]), ('rail_iyz', inertia[1, 2])):
        ET.SubElement(model, 'xacro:property', name=key,
                      value=value if isinstance(value, str) else f'{value:.10g}')
    macros = {False: ET.SubElement(model, 'xacro:macro', name='lab_geometry', params=''),
              True: ET.SubElement(model, 'xacro:macro', name='lab_carriage', params='')}
    for link in robot.findall('link'):
        name = link.get('name')
        macro = macros[name in moving]
        for index, visual in enumerate(link.findall('visual')):
            part = f'{name}_{index}'
            pose = poses[name] @ transform(visual)
            points = vertices(visual.find('geometry'), name, pose) @ pose[:3, :3].T + pose[:3, 3]
            low, high = points.min(axis=0), points.max(axis=0)
            visual.set('name', part)
            origin = visual.find('origin')
            if origin is None:
                origin = ET.SubElement(visual, 'origin')
            origin.set('xyz', fmt(pose[:3, 3]))
            origin.set('rpy', fmt(Rotation.from_matrix(pose[:3, :3]).as_euler('xyz')))
            macro.append(visual)
            # Gazebo retains its moving wheel contacts. Never add fixed wheels.
            if name.startswith('motor'):
                continue
            collision = ET.SubElement(macro, 'collision', name=part)
            ET.SubElement(collision, 'origin', xyz=fmt((low + high) / 2), rpy='0 0 0')
            ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=fmt(high - low))

    ET.indent(model)
    output = DEST / ('manipulation.xacro' if manipulation else 'travel.xacro')
    ET.ElementTree(model).write(output, encoding='utf-8', xml_declaration=True)
    # Machine-readable lift data for navigation. Positions use the driver's
    # convention: metres above the lower limit, 0 to the stroke.
    parts = {}
    for collision in macros[True].findall('collision'):
        low, high = (vector(collision.find('origin').get('xyz')) + sign * vector(
            collision.find('geometry/box').get('size')) / 2 for sign in (-1, 1))
        parts[collision.get('name')] = [low.tolist(), high.tolist()]
    rail = {'stroke_m': stroke, 'position_m': info['extension'], 'mass_kg': mass,
            'moving_collisions': parts, 'revision': REVISION}
    rail_path = DEST / ('rail_manipulation.json' if manipulation else 'rail_travel.json')
    rail_path.write_text(json.dumps(rail, indent=2) + '\n')
    print(f'Generated {output} from {REVISION}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offline', action='store_true', help='reuse previously verified inputs')
    if not parser.parse_args().offline:
        download()
    generate()
    generate(manipulation=True)
