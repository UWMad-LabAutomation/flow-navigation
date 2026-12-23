# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Regression checks for the supplied depth and ESDF contract and yielding."""

from array import array
import math
from types import SimpleNamespace

from geometry_msgs.msg import Transform
import numpy as np
import pytest
from robot_navigation.isaac_inputs import DepthProjection, slice_grid
from robot_navigation.pedestrian import Encounter
from sensor_msgs.msg import CameraInfo, Image


def test_isaac_slice_and_optical_depth_keep_unknowns():
    """Preserve signed/unknown cells, optical units, row padding and a near occluder."""
    from std_msgs.msg import Header
    source = SimpleNamespace(width=5, height=1, resolution=.05,
                             origin=SimpleNamespace(x=-1., y=2.),
                             data=[-1000., math.nan, -.1, .03, .2], unknown_value=-1000.,
                             header=Header(frame_id='odom'))
    grid = slice_grid(source)
    assert list(grid.data) == [-1, -1, 100, 100, 0] and grid.info.origin.position.x == -1.
    info = CameraInfo(width=1, height=2, k=[100., 0., 0., 0., 100., 0., 0., 0., 1.])
    tf = Transform()
    tf.translation.x, tf.translation.z = .2, 1.1
    q = tf.rotation
    q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
    projection = DepthProjection(info, tf)
    for first, expected in [(0, 2.), (100, math.inf), (950, .95)]:
        data = array('B', np.array([first, 123, 2000, 123], dtype='>u2').tobytes())
        image = Image(width=1, height=2, step=4, encoding='16UC1', is_bigendian=1, data=data)
        assert projection.scan(image).ranges[0] == pytest.approx(expected)


@pytest.mark.parametrize('side', [-1, 1])
def test_reserve_only_the_sensed_side_and_stop_without_passing_room(side):
    """Moving returns trigger mirrored reservations. A narrow gap must hold the robot."""
    track, base = Encounter(), np.zeros(2)
    corridor = (np.array([1., 0.]), np.array([0., 1.]), -1.2, 1.2)
    grid = SimpleNamespace(static=None, corridor=lambda *_: corridor)
    assert not track.observe(grid, 0., base, 0., [np.array([2.25, side*.8])])
    zone = track.observe(grid, .4, base, 0., [np.array([2., side*.8])])
    assert len(zone) == 4 and zone[3][1]*side == pytest.approx(1.2)
    assert zone[0][1]*side >= -.1
    assert track.observe(grid, .8, np.array([1.4, 0.]), 0., [])
    assert track.speed == 0.
    assert not track.observe(grid, 4., base, 0., [])
    grid.corridor = lambda *_: None
    track.observe(grid, 5., base, 0., [np.array([1.4, 0.])])
    assert not track.observe(grid, 5.4, base, 0., [np.array([1.1, 0.])])
    assert track.speed == 0.
