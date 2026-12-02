"""Virtual scan visibility and sensor/frame geometry, without ROS."""
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from pm01_navigation_perception.scan_projection import ranges, read_xyz, rotation, yaw


def test_only_observed_directions_receive_ranges_and_nearest_hit_wins():
    scan = ranges([[2., 0., 1.], [1., 0., .5], [-3., 0., .8], [np.nan, 1., 0.]])
    assert np.count_nonzero(np.isfinite(scan)) == 2
    assert scan[360] == 1. and scan[0] == 3.
    assert np.isnan(scan[180])  # Missing returns are not a max-range free ray.


def test_hit_uses_nearest_published_beam_angle():
    step = 2 * math.pi / 720
    for angle, beam in ((.75 * step, 361), (-.25 * step, 360), (math.pi - .25 * step, 0)):
        scan = ranges([[4 * math.cos(angle), 4 * math.sin(angle), .4]])
        assert np.isfinite(scan).nonzero()[0].tolist() == [beam]


def test_physical_range_limits_and_empty_cloud_do_not_fabricate_clear_space():
    assert np.isnan(ranges([[.1, 0., 0.], [13., 0., 0.], [1., np.inf, 0.]])).all()
    assert np.isnan(ranges(np.empty((0, 3)))).all()


def test_tilted_sensor_is_rotated_before_horizontal_projection():
    angle = math.pi/3
    r = rotation(0., math.sin(angle/2), 0., math.cos(angle/2))
    world = np.array([[3., 1., .4]])
    sensor = np.array([.12, 0., 1.])
    raw = (world-sensor)@r
    restored = raw@r.T+sensor
    scan = ranges(restored)
    assert np.nanmin(scan) == pytest.approx(math.sqrt(10.))
    assert yaw(0., math.sin(angle/2), 0., math.cos(angle/2)) == pytest.approx(0.)


def test_organized_big_endian_cloud_with_padding_keeps_xyz():
    data = bytearray(80)
    expected = [[1., 2., 3.], [4., 5., 6.], [7., 8., 9.], [10., 11., 12.]]
    for i, xyz in enumerate(expected): struct.pack_into('>fff', data, (i//2)*40+(i%2)*16, *xyz)
    msg = SimpleNamespace(height=2, width=2, is_bigendian=True, data=data, row_step=40, point_step=16,
                          fields=[SimpleNamespace(name=k, offset=i*4, datatype=7) for i, k in enumerate(('x','y','z'))])
    np.testing.assert_allclose(read_xyz(msg), expected)


@pytest.mark.parametrize('kwargs', [{'range_min': 0.}, {'range_max': .1}, {'beams': 3}])
def test_invalid_scan_geometry_is_rejected(kwargs):
    with pytest.raises(ValueError): ranges([], **kwargs)
