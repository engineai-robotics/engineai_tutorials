"""Planar transforms and bounded scan matching against a saved occupancy map."""
from dataclasses import dataclass
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float
    z: float = 0.

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.x, self.y, self.z, self.yaw)):
            raise ValueError('Pose contains non-finite values')


def yaw_from_quaternion(x, y, z, w):
    values = (x, y, z, w)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('Quaternion contains non-finite values')
    norm = math.hypot(*values)
    if norm < 1e-9:
        raise ValueError('Zero quaternion')
    x, y, z, w = (v/norm for v in values)
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def compose(parent, child):
    c, s = math.cos(parent.yaw), math.sin(parent.yaw)
    return Pose(parent.x+c*child.x-s*child.y,
                parent.y+s*child.x+c*child.y, wrap(parent.yaw+child.yaw),
                parent.z+child.z)


def map_to_odom(map_base, odom_base):
    """T_map_odom = T_map_base * inverse(T_odom_base), at the SAME instant."""
    angle = wrap(map_base.yaw-odom_base.yaw)
    c, s = math.cos(angle), math.sin(angle)
    return Pose(map_base.x-c*odom_base.x+s*odom_base.y,
                map_base.y-s*odom_base.x-c*odom_base.y, angle,
                map_base.z-odom_base.z)


def scan_endpoints(scan):
    distances = np.asarray(scan.ranges)
    valid = np.flatnonzero(np.isfinite(distances) & (distances >= scan.range_min) &
                           (distances < scan.range_max))
    if len(valid) < 18:
        return np.empty((0, 2))
    angles = scan.angle_min + valid * scan.angle_increment
    sectors = np.floor(np.mod(angles, 2*math.pi) / (math.pi/6)).astype(int)
    occupied = np.unique(sectors)
    if len(occupied) < 4:
        return np.empty((0, 2))
    # Limit the influence of dense returns from a single nearby object.
    samples = []
    for sector in occupied:
        beams = valid[sectors == sector]
        samples.extend(beams[np.linspace(0, len(beams)-1, min(8, len(beams)), dtype=int)])
    valid = np.asarray(samples)
    angles = scan.angle_min + valid * scan.angle_increment
    return distances[valid, None] * np.column_stack((np.cos(angles), np.sin(angles)))


class SavedMap:
    """Search around the operator's hint using only the immutable map and actual returns."""

    def __init__(self, cells, resolution, origin):
        self.cells = np.array(cells, dtype=np.int8, copy=True)
        if (self.cells.ndim != 2 or not self.cells.size or not math.isfinite(resolution) or
                resolution <= 0 or not np.isfinite(origin).all()):
            raise ValueError('Invalid saved map geometry')
        self.cells.setflags(write=False)
        self.resolution, self.origin = resolution, origin
        self.height, self.width = self.cells.shape
        sigma = max(.14, resolution)
        radius = math.ceil(2.5*sigma/resolution)
        field = (self.cells >= 65).astype(np.float32)
        # A separable maximum of Gaussians gives the likelihood of the nearest
        # occupied cell. Build it once; unknown and free cells never seed a hit.
        for axis, length in ((0, self.height), (1, self.width)):
            source = np.swapaxes(field, axis, 0)
            out = source.copy()
            for d in range(1, min(radius+1, length)):
                weight = math.exp(-.5*(d*resolution/sigma)**2)
                np.maximum(out[d:], source[:-d]*weight, out=out[d:])
                np.maximum(out[:-d], source[d:]*weight, out=out[:-d])
            field = np.swapaxes(out, axis, 0)
        field.setflags(write=False)
        self.field = field

    def has_structure(self, pose, points):
        """Require map-supported surfaces that constrain both planar translations."""
        if len(points) < 18:
            return False
        ox, oy, heading = self.origin
        c, s = math.cos(heading), math.sin(heading)
        dx, dy = pose.x-ox, pose.y-oy
        a = pose.yaw-heading
        u, v = points.T
        x = np.floor((c*dx+s*dy+math.cos(a)*u-math.sin(a)*v)/self.resolution).astype(int)
        y = np.floor((-s*dx+c*dy+math.sin(a)*u+math.cos(a)*v)/self.resolution).astype(int)
        # Estimate a wall normal on both sides of a likelihood ridge. A
        # wall endpoint can lie exactly on the ridge where its gradient is zero.
        step = max(1, round(.12/self.resolution))
        inside = (x > step) & (x < self.width-step-1) & (y > step) & (y < self.height-step-1)
        keep = np.flatnonzero(inside)
        keep = keep[self.field[y[keep], x[keep]] >= .65]
        if len(keep) < max(12, .36*len(points)):
            return False
        x, y = x[keep], y[keep]
        xx, yy, xy = np.zeros(len(x)), np.zeros(len(x)), np.zeros(len(x))
        for i, j in ((step, 0), (-step, 0), (0, step), (0, -step)):
            col, row = x+i, y+j
            gx = self.field[row, col+1]-self.field[row, col-1]
            gy = self.field[row+1, col]-self.field[row-1, col]
            xx += gx*gx
            yy += gy*gy
            xy += gx*gy
        # Coherent gradients describe extended edges. Isolated round posts
        # and point-like returns contribute little directional information.
        trace = xx+yy
        edges = np.hypot(xx-yy, 2*xy) > .55*np.maximum(trace, 1e-8)
        if np.count_nonzero(edges) < 12:
            return False
        normals = .5*np.arctan2(2*xy[edges], (xx-yy)[edges])
        # Check spatial extent as well as direction: several beams from one
        # small displaced box cannot provide the second wall.
        ends = points[keep[edges]]
        for axis in normals:
            delta = np.abs(np.cos(normals-axis))
            first, second = ends[delta > .9], ends[delta < .55]
            if all(len(group) >= 4 and np.linalg.norm(np.ptp(group, axis=0)) >= .65
                   for group in (first, second)):
                return True
        return False

    def scores(self, poses, points):
        """Score occupied endpoints and penalize known walls in the measured free rays."""
        result = np.zeros(len(poses))
        if not len(points):
            return result
        ox, oy, heading = self.origin
        c, s = math.cos(heading), math.sin(heading)
        sector = np.floor(np.mod(np.arctan2(points[:, 1], points[:, 0]), 2*math.pi)/(math.pi/6)).astype(int)
        # Saturate each sector at four effective beams. Sparse isolated
        # returns never carry the weight of a fully observed sector.
        weights = 1./np.maximum(4, np.bincount(sector)[sector])
        weights /= weights.sum()
        px, py = points.T / self.resolution
        for start in range(0, len(poses), 192):
            x, y, yaw = poses[start:start+192].T
            dx, dy = (x-ox)/self.resolution, (y-oy)/self.resolution
            bx, by = c*dx+s*dy, -s*dx+c*dy
            rot = yaw[:, None]-heading
            rx = np.cos(rot)*px - np.sin(rot)*py
            ry = np.sin(rot)*px + np.cos(rot)*py
            def indices(fraction):
                col = np.floor(bx[:, None]+fraction*rx).astype(np.int32)
                row = np.floor(by[:, None]+fraction*ry).astype(np.int32)
                inside = (col >= 0) & (row >= 0) & (col < self.width) & (row < self.height)
                return (row.clip(0, self.height-1), col.clip(0, self.width-1)), inside
            end, inside = indices(1.)
            hits = np.sum(self.field[end]*inside*weights, axis=1)
            mid, seen = indices(.80)
            along_ray = self.cells[mid]
            blocked = np.sum(((along_ray >= 65) & seen)*weights, axis=1)
            traversed = np.mean((along_ray >= 0) & (along_ray < 65) & seen, axis=1)
            base_x, base_y = np.floor(bx).astype(int), np.floor(by).astype(int)
            floor = self.cells[base_y.clip(0, self.height-1), base_x.clip(0, self.width-1)]
            feasible = ((bx >= 0) & (by >= 0) & (bx < self.width) & (by < self.height) &
                        (floor < 65) & ((floor >= 0) | (traversed >= .10)))
            result[start:start+len(x)] = np.maximum(0., hits-.5*blocked)*feasible
        return result

    def score(self, pose, points):
        return float(self.scores(np.array([[pose.x, pose.y, pose.yaw]]), points)[0])

    def search(self, hint, points, radius, yaw_window, *, local=False):
        if not len(points):
            return None, 'saved_scan_insufficient'
        centre = np.array([hint.x, hint.y, hint.yaw])
        def lattice(around, xy, angles):
            dx, dy, da = np.meshgrid(xy, xy, angles, indexing='ij')
            poses = around + np.column_stack((dx.ravel(), dy.ravel(), da.ravel()))
            offsets = poses-centre
            return poses[(np.hypot(offsets[:, 0], offsets[:, 1]) <= radius+1e-8) &
                         (np.abs(offsets[:, 2]) <= yaw_window+1e-8)]
        def steps(half, step):
            return np.linspace(-half, half, 2*math.ceil(half/step)+1)
        coarse = lattice(centre, steps(radius, .20), steps(yaw_window, math.radians(5)))
        scores = self.scores(coarse, points)
        if scores.max() < .34:
            return None, 'saved_scan_mismatch'
        def refine(rough):
            fine = lattice(rough, steps(.20, .05), steps(math.radians(5), math.radians(1)))
            values = self.scores(fine, points)
            return fine, values
        fine, values = refine(coarse[scores.argmax()])
        best, score = fine[values.argmax()], values.max()
        if score < .52:
            return None, 'saved_scan_mismatch'
        estimate = Pose(float(best[0]), float(best[1]), wrap(best[2]))
        if not self.has_structure(estimate, points):
            return None, 'saved_pose_ambiguous'
        if local and (np.hypot(*(best[:2]-centre[:2])) >= radius-.025 or
                      abs(best[2]-centre[2]) >= yaw_window-math.radians(.5)):
            # A peak at the edge may be the slope of a better match outside the window.
            return None, 'saved_scan_mismatch'
        separation, angle = (.15, math.radians(6)) if local else (.45, math.radians(14))
        def separate(poses):
            return ((np.hypot(poses[:, 0]-best[0], poses[:, 1]-best[1]) >= separation) |
                    (np.abs(poses[:, 2]-best[2]) >= angle))
        other = separate(coarse)
        if np.any(other):
            # Refine the competitor too. Coarse sampling alone can break a true symmetry.
            rough = coarse[other][scores[other].argmax()]
            second, values = refine(rough)
            different = separate(second)
            rival = max(scores[other].max(), values[different].max() if different.any() else 0.)
            if score-rival < .055:
                return None, 'saved_pose_ambiguous'
        return estimate, 'saved_candidate'
