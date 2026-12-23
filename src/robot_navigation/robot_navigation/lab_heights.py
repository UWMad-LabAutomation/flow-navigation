# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Build lab-only height checks for the selected fixed posture."""

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from robot_navigation.lateral_gate import LATERAL_CAP
from robot_navigation.rail_clearance import box_overlaps
from robot_simulation.lab_scene import BANDS, HEIGHT, RESOLUTION, vector
import yaml

LAB_YAW_RATE = .8
LAB_YAW_ACCEL = 1.


def rectangles(travel):
    """Use actual imported bounds, including the mast in all three bands."""
    parts = {}
    for part in ET.parse(travel).iter('collision'):
        center = vector(part.find('origin').get('xyz'))
        half = vector(part.find('geometry/box').get('size')) / 2
        parts[part.get('name')] = (center - half, center + half)
    base = parts.pop('base_0')
    mast = parts.pop('linear_lift_0')
    rail = parts.pop('linear_lift_holder_0')
    if rail[0][2] < .88 - 1e-6 or base[1][2] > .35 or mast[1][2] > HEIGHT:
        raise ValueError('Unexpected geometry. Recheck lab height bands.')
    # Wheel contacts extend to ±0.27 m. The shelf and Gemini extend to X=0.321.
    boxes = {
        'Base': (1, np.minimum(base[0], [-.27, -.27, 0]),
                 np.maximum(base[1], [.27, .27, .35])),
        'Gemini': (1, np.array([.22, -.062, 0.]), np.array([.321, .062, .35])),
        'Elevator': (6, np.array([*mast[0][:2], .35]), mast[1]),
        'Rail': (4, *rail),
    }
    for name, prefix in (('LeftArm', 'left_'), ('RightArm', 'right_'), ('Head', 'ego_')):
        group = [parts.pop(k) for k in list(parts) if k.startswith(prefix)]
        lo, hi = np.min(group, axis=(0, 1)), np.max(group, axis=(0, 1))
        if lo[2] < .88 or hi[2] > HEIGHT:
            raise ValueError(f'{name} outside upper band')
        boxes[name] = (4, lo, hi)
    if parts:
        raise ValueError(f'Unclassified components: {list(parts)}')
    return boxes


def rail_model(travel):
    """Read the lift data written beside the generated travel model."""
    travel = Path(travel)
    path = travel.with_name('rail_travel.json')
    data = json.loads(path.read_text())
    stroke, position = float(data['stroke_m']), float(data['position_m'])
    if not (math.isfinite(stroke + position) and 0 < position < stroke):
        raise ValueError(f'Invalid lift data in {path}')
    # Heights are quoted for the top of the arm-mount beam: the lab-twin rail-holder box.
    top = float(data['moving_collisions']['linear_lift_holder_0'][1][2])
    return {'stroke': stroke, 'position': position, 'moving': set(data['moving_collisions']),
            'beam_top_at_zero': top, 'height_offset': top - position,
            'q_min': -position, 'q_max': stroke - position}


def moving_components(travel):
    """Name the components carried by the rail: every part must be a lift-carried one."""
    moving = rail_model(travel)['moving']
    groups = {'Rail': ['linear_lift_holder_0'], 'LeftArm': [], 'RightArm': [], 'Head': []}
    for part in ET.parse(travel).iter('collision'):
        name = part.get('name')
        for key, prefix in (('LeftArm', 'left_'), ('RightArm', 'right_'), ('Head', 'ego_')):
            if name.startswith(prefix):
                groups[key].append(name)
    return {key for key, names in groups.items() if names and all(n in moving for n in names)}


def check_bounds(spawn, name, lo, hi, labels, boxes):
    """Check a padded oriented body against the actual static bounds at its height."""
    x, y, yaw = spawn
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    center = (lo + hi) / 2 @ rotation.T + [x, y]
    half = (hi - lo) / 2
    hits = np.flatnonzero(box_overlaps(center, half, yaw, boxes))
    if hits.size:
        raise ValueError(f'{name} at {spawn} overlaps {labels[hits[0]]}')


def polygon(lo, hi):
    """List rectangle corners in the base frame."""
    return [[hi[0], hi[1]], [hi[0], lo[1]], [lo[0], lo[1]], [lo[0], hi[1]]]


def configure(params, travel, output, origin, spawn, lateral_zones=None):
    """Share one set of padded bounds across spawn, planner, controller and monitor."""
    layers = np.load(output / 'bands.npy')
    xy = np.array(spawn[:2])
    if (xy < origin).any() or (xy >= origin + np.array(layers.shape[::-1]) * RESOLUTION).any():
        raise ValueError('Lab spawn lies outside the map')
    filename = output / 'height_map.txt'
    cm = params['global_costmap']['global_costmap']['ros__parameters']
    pad = cm['footprint_padding']
    monitor = params['collision_monitor']['ros__parameters']
    monitor['FootprintApproach']['sources_names'] = ['scan']
    for name, (_, bottom, top) in zip(('low', 'middle', 'upper'), BANDS):
        monitor['observation_sources'].append(name)
        monitor[name] = {
            'type': 'pointcloud', 'topic': '/camera/depth/points',
            'min_height': max(.10, bottom), 'max_height': top, 'enabled': True,
        }
    bounds = []
    for line in (output / 'lab_bounds.txt').read_text().splitlines():
        label, values = line.split(maxsplit=1)
        xyz = vector(values)
        if len(xyz) != 7 or not np.isfinite(xyz).all():
            raise ValueError(f'Invalid bounds for {label}')
        bounds.append((label, xyz[:3], xyz[3:6], xyz[6]))
    rail = rail_model(travel)
    carried = moving_components(travel)
    rows, monitor_heights = [], {}
    for name, (mask, lower, upper) in rectangles(travel).items():
        lo, hi = lower[:2] - pad, upper[:2] + pad
        points = polygon(lo, hi)
        lift = name in carried
        # Candidates: everything overlapping any height this component can reach.
        bottom = lower[2] + (rail['q_min'] if lift else 0)
        top = upper[2] + (rail['q_max'] if lift else 0)
        obstacles = [(label, *((a[:2] + b[:2]) / 2), *((b[:2] - a[:2]) / 2), a[2], b[2], yaw)
                     for label, a, b, yaw in bounds if a[2] <= top and b[2] >= bottom]
        # The spawn is at the exported pose (joint position zero).
        resting = [o for o in obstacles if o[5] <= upper[2] and o[6] >= lower[2]]
        check_bounds(spawn, name, lo, hi, [o[0] for o in resting],
                     np.array([o[1:] for o in resting]))
        rows.append(([name, *((hi + lo) / 2), *((hi - lo) / 2), lower[2], upper[2], int(lift)],
                     obstacles))
        sources = [n for i, n in enumerate(('low', 'middle', 'upper')) if mask & (1 << i)]
        # Refine the 88+ cm cloud for raised components so the monitor
        # does not treat a tabletop below the rail as an arm collision.
        if mask == 4:
            source = name.lower() + '_points'
            monitor['observation_sources'].append(source)
            monitor[source] = {**monitor['upper'], 'min_height': float(lower[2]),
                               'max_height': float(upper[2])}
            sources = [source]
            if lift:
                monitor_heights[source] = (float(lower[2]), float(upper[2]))
        monitor['polygons'].append(name)
        monitor[name] = {
            'type': 'polygon', 'action_type': 'approach', 'points': json.dumps(points),
            'sources_names': sources, 'time_before_collision': 1.2,
            'simulation_time_step': .05, 'min_points': 1, 'enabled': True,
        }
    with filename.open('w') as stream:
        print('v2', layers.shape[1], layers.shape[0], *origin, len(rows),
              rail['q_min'], rail['q_max'], file=stream)
        for row, obstacles in rows:
            print(*row, len(obstacles), file=stream)
            for obstacle in obstacles:
                print(*obstacle, file=stream)
        np.savetxt(stream, layers, fmt='%d')

    # Nav2's flat search and path validity checks use a central core. The
    # full collision test happens on the resulting path and on MPPI samples.
    for key in ('local_costmap', 'global_costmap'):
        costmap = params[key][key]['ros__parameters']
        costmap.update(global_frame='map', rolling_window=False,
                       footprint=json.dumps(polygon([-.18, -.18], [.18, .18])))
        costmap['obstacle_layer']['footprint_clearing_enabled'] = False
    params['planner_server']['ros__parameters']['GridBased']['height_file'] = str(filename)
    # Hold the base still unless navigation owns the robot (see mode_manager).
    limiter = params['planar_velocity_limiter']['ros__parameters']
    limiter.update(gate_on_mode=True, max_yaw_rate=LAB_YAW_RATE)
    smoother = params['velocity_smoother']['ros__parameters']
    # Match the lab controller yaw limits at both downstream command stages.
    smoother['max_velocity'][2] = LAB_YAW_RATE
    smoother['min_velocity'][2] = -LAB_YAW_RATE
    smoother['max_accel'][2] = LAB_YAW_ACCEL
    smoother['max_decel'][2] = -LAB_YAW_ACCEL
    controller = params['controller_server']['ros__parameters']
    controller['progress_checker'].update(plugin='nav2_controller::PoseProgressChecker',
                                          required_movement_angle=.25)
    follow = controller['FollowPath']
    if lateral_zones:
        # Plan with the same corridor speed and exceptions that the gate enforces.
        zones = [float(v) for zone in lateral_zones for v in zone]
        limiter.update(lateral_zones=zones,
                       resume_accel=[float(v) for v in smoother['max_accel'][:2]])
        follow['critics'].append('LateralVelocityCritic')
        follow['LateralVelocityCritic'] = {
            'lateral_zones': zones.copy(), 'lateral_cap': LATERAL_CAP}
    follow['critics'].append('HeightCritic')
    follow['HeightCritic'] = {'height_file': str(filename)}
    with (output / 'height_params.yaml').open('w') as stream:
        yaml.safe_dump(params, stream, sort_keys=False)
    return {'height_file': str(filename), 'stroke': rail['stroke'],
            'position_at_zero': rail['position'], 'height_offset': rail['height_offset'],
            'beam_top_at_zero': rail['beam_top_at_zero'],
            'monitor_sources': sorted(monitor_heights),
            'monitor_min_heights': [monitor_heights[k][0] for k in sorted(monitor_heights)],
            'monitor_max_heights': [monitor_heights[k][1] for k in sorted(monitor_heights)]}


def wait_recovery(source, output):
    """Keep retries but avoid backing up with only the flat footprint."""
    tree = ET.parse(source)
    for backup in tree.findall('.//BackUp'):
        backup.clear()
        backup.tag = 'Wait'
        backup.set('wait_duration', '2.0')
    destination = output / source.name
    tree.write(destination)
    return str(destination)
