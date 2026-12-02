"""Geometry for a gravity-aligned virtual scan; no ROS or robot dependency."""
import math

import numpy as np
from pm01_navigation_core.geometry import rotation_xyzw as rotation
from pm01_navigation_core.pointcloud import read_xyz


def yaw(x, y, z, w):
    r = rotation(x, y, z, w)
    return math.atan2(r[1, 0], r[0, 0])


def ranges(points, *, beams=720, range_min=.6, range_max=12., height_band=None):
    """Nearest actual hit per azimuth; unobserved bins remain NaN.

    In particular, missing points do not prove the full ray free. The caller
    supplies points already transformed to a yaw-only, gravity-aligned frame.
    """
    if beams < 8 or not math.isfinite(range_min+range_max) or not 0 < range_min < range_max:
        raise ValueError('Invalid virtual scan limits')
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if height_band is not None:
        low, high = height_band
        points = points[(points[:, 2] >= low) & (points[:, 2] <= high)]
    distance = np.hypot(points[:, 0], points[:, 1])
    valid = np.isfinite(points).all(axis=1) & (distance >= range_min) & (distance <= range_max)
    xy, distance = points[valid, :2], distance[valid]
    index = np.floor((np.arctan2(xy[:, 1], xy[:, 0])+math.pi)/(2*math.pi/beams) + .5).astype(int) % beams
    result = np.full(beams, np.inf, dtype=np.float32)
    np.minimum.at(result, index, distance)
    result[~np.isfinite(result)] = np.nan
    return result
