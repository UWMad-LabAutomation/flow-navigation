# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Build a temporary 80 cm passage in the seed 4230490790 maze and occupancy map."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from robot_simulation.maze_generator import generate_artifacts


def main():
    """Add two aligned wall boxes along map Y and print the new launch directory."""
    output = Path(tempfile.mkdtemp(prefix='flow_sidestep_80_'))
    template = Path(get_package_share_directory('robot_simulation')) / 'worlds/flow_base.sdf'
    generate_artifacts(template, output, seed=4230490790)
    world = output / 'maze_world.sdf'
    image = output / 'maze.pgm'
    header = b'P5\n1050 1050\n255\n'
    pgm = bytearray(image.read_bytes())
    assert pgm.startswith(header) and len(pgm) == len(header) + 1050 ** 2
    sdf = world.read_text()
    for name, x in [('west', -22.90), ('east', -22.00)]:
        # Each wall spans y=19.5 to 22.0. Floor coordinates start at (-26.25, -26.25).
        geometry = '<geometry><box><size>0.10 2.50 0.50</size></box></geometry>'
        wall = f"""
    <model name="narrow_{name}">
      <static>true</static><pose>{x} 20.75 0.25 0 0 0</pose>
      <link name="body">
        <collision name="wall">{geometry}</collision>
        <visual name="wall">{geometry}</visual>
      </link>
    </model>
"""
        sdf = sdf.replace('</world>', wall + '</world>')
        col = round((x - 0.05 + 26.25) / 0.05)
        for row in range(85, 135):
            start = len(header) + row * 1050 + col
            assert min(pgm[start:start + 2]) > 200
            pgm[start:start + 2] = b'\0\0'
    image.write_bytes(pgm)
    world.write_text(sdf)
    print(output)


if __name__ == '__main__':
    main()
