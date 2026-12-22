#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Draw the hallway floor texture: 1 ft square tiles, white marble and beige, set on the diagonal.

The image is one repeat of the pattern. A checkerboard of side s turned 45 degrees repeats every
s * sqrt(2) in x and in y, so the texture covers that square and the floor maps it by world
position. Run it once; the PNG is checked in at worlds/props/hall_tile/hall_tile.png.
"""

import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image

TILE = 0.3048
PERIOD = TILE * math.sqrt(2)
SIZE = 1024
GROUT = 0.004


def main(output):
    """Write the texture to the given path."""
    rng = np.random.default_rng(7)
    axis = (np.arange(SIZE) + 0.5) / SIZE * PERIOD
    x, y = np.meshgrid(axis, axis)
    u, v = (x + y) / math.sqrt(2), (x - y) / math.sqrt(2)
    iu, iv = np.floor(u / TILE), np.floor(v / TILE)
    fu, fv = u / TILE - iu, v / TILE - iv
    white = ((iu + iv) % 2 == 0)

    def periodic_noise(octaves, seed):
        gen = np.random.default_rng(seed)
        out = np.zeros((SIZE, SIZE))
        for k in range(1, octaves + 1):
            for _ in range(3):
                a, b = gen.integers(-k, k + 1, 2)
                phase = gen.uniform(0, 2 * math.pi)
                out += np.sin(2 * math.pi * (a * x + b * y) / PERIOD + phase) / k
        return out

    warp = periodic_noise(2, 1)
    cloud = periodic_noise(3, 3)
    cloud = cloud / (np.abs(cloud).max() + 1e-9)

    def vein(a, b, seed, sharp):
        line = np.abs(np.sin(2 * math.pi * (a * x + b * y) / PERIOD + 0.9 * warp
                             + 0.35 * periodic_noise(3, seed)))
        return np.exp(-(line * sharp) ** 2)

    veins = 0.9 * vein(1, 2, 4, 9) + 0.5 * vein(3, -1, 5, 14) + 0.35 * vein(2, 5, 6, 20)
    veins = np.clip(veins, 0, 1) * (0.5 + 0.5 * cloud)
    mottle = periodic_noise(6, 2)
    mottle = (mottle - mottle.mean()) / (np.abs(mottle).max() + 1e-9)
    grain = rng.normal(0, 0.01, (SIZE, SIZE))
    marble = np.array([0.86, 0.86, 0.85])[None, None, :] * (1 + 0.025 * cloud[..., None])
    marble = marble - 0.16 * veins[..., None] * np.array([1.0, 1.0, 0.95])
    beige = np.array([0.76, 0.70, 0.58])[None, None, :] * (1 + 0.06 * mottle[..., None])
    image = np.where(white[..., None], marble, beige) + grain[..., None]
    edge = np.minimum.reduce([fu, 1 - fu, fv, 1 - fv]) * TILE
    image = np.where((edge < GROUT / 2)[..., None], np.array([0.72, 0.70, 0.65]), image)
    Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8)).save(output)


if __name__ == '__main__':
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path('worlds/props/hall_tile/hall_tile.png'))
