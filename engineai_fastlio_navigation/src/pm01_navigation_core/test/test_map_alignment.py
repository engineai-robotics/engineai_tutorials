from pathlib import Path
import math
import random
import sys
import unittest
from types import SimpleNamespace
import numpy as np
from pm01_navigation_core.localization.map_alignment import Pose, compose, map_to_odom, wrap, yaw_from_quaternion
from pm01_navigation_core.localization.map_alignment import SavedMap, scan_endpoints

class AlignmentTests(unittest.TestCase):

    def assertPose(self, a, b):
        for (x, y) in ((a.x, b.x), (a.y, b.y), (a.z, b.z), (wrap(a.yaw - b.yaw), 0.0)):
            self.assertAlmostEqual(x, y, places=9)

    def test_doorway_example_does_not_assume_odom_origin_matches_map(self):
        (desired, measured) = (Pose(5.0, 3.0, math.pi / 2), Pose(2.0, -1.0, 0.3, 0.2))
        self.assertPose(compose(map_to_odom(desired, measured), measured), desired)

    def test_motion_after_alignment_remains_in_saved_map_coordinates(self):
        alignment = map_to_odom(Pose(5.0, 3.0, math.pi / 2), Pose(0.0, 0.0, 0.0))
        self.assertPose(compose(alignment, Pose(1.0, 0.0, 0.0)), Pose(5.0, 4.0, math.pi / 2))

    def test_composition_identity_for_rotated_nonzero_odometry(self):
        rng = random.Random(37)
        for _ in range(200):
            m = Pose(*(rng.uniform(-20.0, 20.0) for _ in range(4)))
            o = Pose(*(rng.uniform(-20.0, 20.0) for _ in range(4)))
            self.assertPose(compose(map_to_odom(m, o), o), Pose(m.x, m.y, wrap(m.yaw), m.z))

    def test_invalid_pose_or_orientation_is_not_admitted(self):
        for value in (math.inf, math.nan):
            with self.assertRaises(ValueError):
                Pose(value, 0.0, 0.0)
        with self.assertRaises(ValueError):
            yaw_from_quaternion(0.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(yaw_from_quaternion(0.0, 0.0, 2.0, 2.0), math.pi / 2)
def test_saved_hint_is_refined_in_a_rotated_map_frame():
    cells = np.zeros((120, 140), dtype=np.int8)
    cells[[1, -2], :] = 100
    cells[:, [1, -2]] = 100
    cells[20:39, 50:56] = cells[64:78, 71:96] = cells[50:57, 14:27] = 100
    origin = Pose(4., -9., .6)
    local = Pose(4.4, 5.7, -.25)
    truth = compose(origin, local)
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    depths = np.arange(.6, 12., .025)
    cols = np.floor((local.x+np.cos(angles[:, None]+local.yaw)*depths)/.1).astype(int)
    rows = np.floor((local.y+np.sin(angles[:, None]+local.yaw)*depths)/.1).astype(int)
    hit = cells[rows.clip(0,119), cols.clip(0,139)] == 100
    scan = SimpleNamespace(ranges=np.where(hit.any(axis=1), depths[np.argmax(hit,axis=1)], np.nan),
                           range_min=.6, range_max=12., angle_min=-math.pi, angle_increment=math.pi/180)
    atlas = SavedMap(cells,.1,(origin.x,origin.y,origin.yaw))
    hint = Pose(truth.x+.85,truth.y-.45,truth.yaw+math.radians(27))
    found, _ = atlas.search(hint,scan_endpoints(scan),1.5,math.pi/4)
    assert found is not None
    assert math.hypot(found.x-truth.x,found.y-truth.y) < .13
    assert abs(wrap(found.yaw-truth.yaw)) < math.radians(3)


def test_parallel_corridor_walls_leave_the_position_along_the_corridor_ambiguous():
    cells = np.zeros((100,220),dtype=np.int8)
    cells[[30,70],:] = 100
    atlas = SavedMap(cells,.1,(0.,0.,0.))
    angles = np.linspace(-math.pi,math.pi,360,endpoint=False)
    reaches_wall = np.abs(np.sin(angles)) > .35
    distances = np.full(len(angles),np.nan)
    distances[reaches_wall] = 2./np.abs(np.sin(angles[reaches_wall]))
    scan = SimpleNamespace(ranges=distances,range_min=.6,range_max=12.,angle_min=-math.pi,
                           angle_increment=math.pi/180)
    found, reason = atlas.search(Pose(10.,5.2,.2),scan_endpoints(scan),1.5,math.pi/4)
    assert found is None and reason == 'saved_pose_ambiguous'
    scan.ranges[:] = np.nan
    assert atlas.search(Pose(10.,5.,0.),scan_endpoints(scan),1.5,math.pi/4)[1] == 'saved_scan_insufficient'


if __name__ == '__main__':
    unittest.main()
