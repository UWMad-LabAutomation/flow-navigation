#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""
Draw the original textures used by the room 129 set dressing.

All images are drawn here from shapes and noise, so they are original work. Run it once from
this package's folder; the PNGs are checked in under worlds/props/.
"""

import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

PROPS = Path('worlds/props')


def save(image, folder, name):
    """Write an image under worlds/props/<folder>."""
    (PROPS / folder).mkdir(parents=True, exist_ok=True)
    image.save(PROPS / folder / name)


def wall_liner():
    """Draw a tileable gold damask, one repeat per 0.5 m."""
    size = 512
    base = Image.new('RGB', (size, size), (205, 184, 118))
    rng = np.random.default_rng(3)
    noise = rng.normal(0, 4, (size, size, 1))
    base = Image.fromarray(np.clip(np.asarray(base) + noise, 0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(base)
    dark, light = (166, 142, 78), (224, 206, 142)
    centres = [(size / 2, size / 2), (0, 0), (size, 0), (0, size), (size, size)]
    for cx, cy in centres:
        for scale, colour in ((1.0, dark), (0.55, light)):
            r = 120 * scale
            draw.ellipse([cx - r * .45, cy - r, cx + r * .45, cy + r], fill=colour)
            draw.ellipse([cx - r, cy - r * .45, cx + r, cy + r * .45], fill=colour)
        for k in range(8):
            a = k * math.pi / 4 + math.pi / 8
            x, y = cx + 78 * math.cos(a), cy + 78 * math.sin(a)
            draw.ellipse([x - 13, y - 13, x + 13, y + 13], fill=dark)
        draw.ellipse([cx - 14, cy - 14, cx + 14, cy + 14], fill=(205, 184, 118))
    # Small diamonds between the large motifs.
    for cx, cy in ((size / 2, 0), (size / 2, size), (0, size / 2), (size, size / 2)):
        draw.polygon([(cx, cy - 34), (cx + 22, cy), (cx, cy + 34), (cx - 22, cy)], fill=dark)
    save(base.filter(ImageFilter.GaussianBlur(1.2)), 'wall_liner', 'liner_gold.png')


def plank_deck():
    """Draw honey-coloured boards, 0.15 m wide, in a repeat of 1.2 m."""
    width, height, rows = 1024, 1024, 8
    rng = np.random.default_rng(5)
    image = Image.new('RGB', (width, height))
    draw = ImageDraw.Draw(image)
    row_h = height // rows
    for r in range(rows):
        x = -int(rng.integers(0, width // 2))
        while x < width:
            length = int(rng.integers(width // 3, width // 2 + 120))
            tone = rng.uniform(0.86, 1.08)
            colour = tuple(int(c * tone) for c in (196, 146, 86))
            draw.rectangle([x, r * row_h, x + length, (r + 1) * row_h], fill=colour)
            draw.rectangle([x, r * row_h, x + length, (r + 1) * row_h], outline=(96, 66, 38),
                           width=2)
            x += length
    pixels = np.asarray(image).astype(float)
    ripple = 5 * np.sin(np.arange(width) / 7.0)[None, :, None]
    grain = rng.normal(0, 6, (height, width, 1)) + ripple
    image = Image.fromarray(np.clip(pixels + grain, 0, 255).astype(np.uint8))
    save(image.filter(ImageFilter.GaussianBlur(0.8)), 'plank_deck', 'deck_boards.png')


def floor_mat():
    """Draw an area rug with a border, a medallion and a field of small motifs."""
    w, h = 1024, 768
    image = Image.new('RGB', (w, h), (92, 112, 128))
    draw = ImageDraw.Draw(image)
    cream, rose, navy, sage = (226, 212, 176), (160, 84, 92), (44, 58, 92), (128, 146, 118)
    for inset, colour in ((0, navy), (26, cream), (44, rose), (96, navy), (112, cream),
                          (128, sage)):
        draw.rectangle([inset, inset, w - inset, h - inset], fill=colour)
    for x in range(160, w - 150, 56):
        for y in range(160, h - 150, 56):
            draw.polygon([(x, y - 14), (x + 14, y), (x, y + 14), (x - 14, y)],
                         fill=cream if (x + y) // 56 % 2 else rose)
    for r, colour in ((250, navy), (232, cream), (200, rose), (150, sage), (100, navy),
                      (60, cream), (24, rose)):
        draw.ellipse([w / 2 - r, h / 2 - r * .62, w / 2 + r, h / 2 + r * .62], fill=colour)
    for k in range(12):
        a = k * math.pi / 6
        x, y = w / 2 + 215 * math.cos(a), h / 2 + 135 * math.sin(a)
        draw.ellipse([x - 12, y - 12, x + 12, y + 12], fill=cream)
    rng = np.random.default_rng(9)
    pixels = np.asarray(image).astype(float) + rng.normal(0, 7, (h, w, 1))
    save(Image.fromarray(np.clip(pixels, 0, 255).astype(np.uint8)).filter(
        ImageFilter.GaussianBlur(0.9)), 'floor_mat', 'mat_floral.png')


def notices():
    """Draw three pictures: a group portrait, a landscape and a still life."""
    skin, dark = (226, 176, 140), (42, 30, 28)
    portrait = Image.new('RGB', (480, 640), (118, 40, 34))
    d = ImageDraw.Draw(portrait)
    for cx, tint in ((130, (238, 196, 160)), (240, skin), (350, (214, 160, 126))):
        d.ellipse([cx - 62, 150, cx + 62, 330], fill=tint)
        d.pieslice([cx - 70, 120, cx + 70, 260], 180, 360, fill=(70, 40, 24))
        d.rectangle([cx - 20, 320, cx + 20, 380], fill=tint)
        d.polygon([(cx - 120, 640), (cx - 70, 370), (cx + 70, 370), (cx + 120, 640)],
                  fill=(36, 36, 70) if cx != 240 else (170, 40, 40))
        for ex in (-22, 22):
            d.ellipse([cx + ex - 8, 220, cx + ex + 8, 232], fill=dark)
        d.arc([cx - 18, 262, cx + 18, 290], 20, 160, fill=dark, width=3)
    save(portrait.filter(ImageFilter.GaussianBlur(1.5)), 'framed_notice', 'notice_group.png')

    land = Image.new('RGB', (800, 560))
    d = ImageDraw.Draw(land)
    for y in range(560):
        t = y / 560
        d.line([(0, y), (800, y)], fill=(int(90 + 150 * t), int(130 + 90 * t), int(190 - 40 * t)))
    d.ellipse([560, 90, 640, 170], fill=(250, 232, 170))
    d.polygon([(0, 330), (170, 230), (360, 320), (540, 210), (800, 340), (800, 560), (0, 560)],
              fill=(88, 112, 78))
    d.polygon([(0, 420), (250, 360), (520, 430), (800, 380), (800, 560), (0, 560)],
              fill=(58, 86, 54))
    for x, y in ((120, 410), (400, 400), (640, 380)):
        d.rectangle([x, y, x + 46, y + 34], fill=(196, 172, 140))
        d.polygon([(x - 6, y), (x + 23, y - 24), (x + 52, y)], fill=(140, 60, 40))
    save(land.filter(ImageFilter.GaussianBlur(1.5)), 'framed_notice', 'notice_valley.png')

    still = Image.new('RGB', (640, 480), (40, 34, 36))
    d = ImageDraw.Draw(still)
    d.rectangle([0, 340, 640, 480], fill=(112, 76, 48))
    d.ellipse([170, 280, 470, 400], fill=(184, 150, 70))
    for x, y, c in ((250, 270, (190, 40, 36)), (330, 250, (214, 160, 40)),
                    (400, 276, (120, 160, 56)), (300, 296, (170, 50, 70))):
        d.ellipse([x - 38, y - 38, x + 38, y + 38], fill=c)
    save(still.filter(ImageFilter.GaussianBlur(1.5)), 'framed_notice', 'notice_bowl.png')


if __name__ == '__main__':
    wall_liner()
    plank_deck()
    floor_mat()
    notices()
