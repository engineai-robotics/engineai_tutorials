"""Localized ray integration for every cell of a seeded navigation map.

The seed is a finite prior, not a permanent obstacle mask. Actual low rays
update column free evidence; obstacle returns update occupancy. Height voxels
remember observed obstacles so rays above/below them cannot erase them. No
component size, isolation, elapsed-time decay or simulator truth is used.
"""
from array import array
import math

import numpy as np
from .ray_tracing import trace_free
from pm01_navigation_core.ground.flat_ground import GroundPlane, estimate_ground, near_ground_noise


def empty_grid(resolution, size_m, max_cells=1_000_000):
    """A new session starts unknown, with no occupied or free prior cells."""
    if not np.isfinite([resolution, size_m]).all() or resolution <= 0 or size_m <= 0:
        raise ValueError('Invalid new-map geometry')
    side = math.ceil(size_m/resolution)
    if side*side > max_cells:
        raise MemoryError('New map exceeds configured cell capacity')
    return np.full((side, side), -1, np.int16), (-side*resolution/2, -side*resolution/2, 0.)


class OccupancyUpdater:
    def __init__(self, data, resolution, origin, *, ground_z=0.0,
                 obstacle_height=0.05, max_height=1.8, max_range=12.0,
                 height_resolution=0.10, ray_clearance=0.15, adaptive_ground=False,
                 near_ground_filter=False, near_ground_band_max=.06,
                 near_ground_support_radius=.20):
        self.prior = np.asarray(data, dtype=np.int16).copy()
        if (self.prior.ndim != 2 or not self.prior.size or
                np.any((self.prior < -1) | (self.prior > 100))):
            raise ValueError('Expected a nonempty ROS occupancy grid')
        if (len(origin) != 3 or not np.isfinite([resolution, *origin, ground_z,
                obstacle_height, max_height, max_range, height_resolution, ray_clearance]).all() or
                resolution <= 0 or obstacle_height <= 0 or max_height <= obstacle_height or
                max_range <= 0.6 or height_resolution <= 0 or ray_clearance < 0):
            raise ValueError('Invalid grid geometry or lidar limits')
        self.resolution, self.origin = float(resolution), tuple(origin)
        self.ground_z, self.obstacle_height = ground_z, obstacle_height
        self.max_height, self.max_range = max_height, max_range
        self.height_resolution = height_resolution
        self.ray_clearance = ray_clearance
        self.adaptive_ground = adaptive_ground
        self.near_ground_filter = near_ground_filter
        self.near_ground_band_max = near_ground_band_max
        self.near_ground_support_radius = near_ground_support_radius
        if near_ground_filter and (
                not np.isfinite([near_ground_band_max, near_ground_support_radius]).all() or
                not obstacle_height < near_ground_band_max <= max_height or
                near_ground_support_radius <= 0):
            raise ValueError('Invalid near-ground filter configuration')
        self.height_bins = math.ceil((max_height-obstacle_height)/height_resolution)
        self.data = self.prior.copy()
        self.column_state = self.prior.copy()
        # All cells use the same bounded hit/miss evidence. Even occupied seed
        # cells can clear; only genuinely observed space can change the prior.
        self.evidence = np.where(self.prior >= 65, 6,
                                 np.where(self.prior >= 0, -3, 0)).astype(np.int16)
        shape = (self.height_bins, self.prior.size)
        self.voxel_evidence = np.zeros(shape, np.int16)
        self.voxel_occupied = np.zeros(shape, bool)
        self.observed = np.zeros_like(self.prior, bool)
        self.observed_cells = 0
        self.occupied_height_voxels = 0
        # Observation metadata is independent of the seed and survives grid
        # growth. Used by the continuous odom layer when adopting a SLAM map.
        self.observed_stamp = np.full_like(self.prior, -math.inf, dtype=float)
        self.hit_stamp = np.full_like(self.prior, -math.inf, dtype=float)
        self.low_stamp = np.full_like(self.prior, -math.inf, dtype=float)
        self.low_misses = np.zeros_like(self.prior, dtype=np.uint8)
        # Compact IDs retain the exact float64 source time and keyframe anchor
        # without adding two large arrays to every height voxel.
        self.observation_stamps = array('d', [float('-inf')])
        self.observation_anchors = array('q', [-1])
        self.low_observation = np.zeros_like(self.prior, dtype=np.uint32)
        self.voxel_observation = np.zeros(shape, dtype=np.uint32)
        self.voxel_hit_observation = np.zeros(shape, dtype=np.uint32)
        # Continuous hit positions survive graph corrections. Raster cell
        # centres must not become a new measurement at each optimization.
        self.hit_positions = {}
        # Only recently contradicted, occupied height voxels need extra state.
        self._through_observations = {}
        # Bounded provenance: cumulative votes can span multiple graph anchors.
        # A nonrigid optimization cannot assign that whole sum to its last
        # observation. One byte per cell/voxel marks sums needing revalidation.
        self.low_mixed_anchors = np.zeros_like(self.prior, dtype=bool)
        self.voxel_mixed_anchors = np.zeros(shape, dtype=bool)
        self.frames, self.last_stamp = 0, -math.inf
        self.last_touched = np.empty(0, dtype=np.int64)

    def cell(self, x, y):
        dx, dy = x-self.origin[0], y-self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return (math.floor((c*dx+s*dy)/self.resolution),
                math.floor((-s*dx+c*dy)/self.resolution))

    def rebase(self, data, resolution, origin):
        """Adopt an optimized SLAM grid without retaining corrected ghosts.

        Live observations survive only where grids align in world coordinates
        AND the old and new priors agree. Changed prior cells discard their
        old height memory; arbitrary resampling also discards the live overlay.
        """
        options = {k: getattr(self, k) for k in (
            'ground_z', 'obstacle_height', 'max_height', 'max_range', 'height_resolution',
            'ray_clearance', 'adaptive_ground', 'near_ground_filter',
            'near_ground_band_max', 'near_ground_support_radius')}
        new = OccupancyUpdater(data, resolution, origin, **options)
        angle = math.atan2(math.sin(origin[2]-self.origin[2]), math.cos(origin[2]-self.origin[2]))
        compatible = abs(resolution-self.resolution) < 1e-9 and abs(angle) < 1e-8
        preserved = 0
        if compatible:
            c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
            dx, dy = origin[0]-self.origin[0], origin[1]-self.origin[1]
            shift = np.array([(c*dx+s*dy)/resolution, (-s*dx+c*dy)/resolution])
            compatible = np.max(np.abs(shift-np.rint(shift))) < 1e-4
        if compatible:
            dx, dy = np.rint(shift).astype(int)
            oh, ow = self.prior.shape; nh, nw = new.prior.shape
            x0, x1, y0, y1 = max(0, -dx), min(nw, ow-dx), max(0, -dy), min(nh, oh-dy)
            if x0 < x1 and y0 < y1:
                old_slice = np.s_[y0+dy:y1+dy, x0+dx:x1+dx]
                new_slice = np.s_[y0:y1, x0:x1]
                unchanged = self.prior[old_slice] == new.prior[new_slice]
                preserved = int((unchanged & self.observed[old_slice]).sum())
                for field in ('data', 'column_state', 'evidence', 'observed',
                              'observed_stamp', 'hit_stamp', 'low_stamp', 'low_misses', 'low_observation',
                              'low_mixed_anchors'):
                    target = getattr(new, field)[new_slice]
                    np.copyto(target, getattr(self, field)[old_slice], where=unchanged)
                for field in ('voxel_evidence', 'voxel_occupied', 'voxel_observation',
                              'voxel_hit_observation', 'voxel_mixed_anchors'):
                    target = getattr(new, field).reshape(new.height_bins, nh, nw)[:, new_slice[0], new_slice[1]]
                    source = getattr(self, field).reshape(self.height_bins, oh, ow)[:, old_slice[0], old_slice[1]]
                    np.copyto(target, source, where=unchanged[None, :, :])
                for voxel, position in self.hit_positions.items():
                    level, column = divmod(voxel, oh*ow)
                    row, col = divmod(column, ow)
                    nr, nc = row-dy, col-dx
                    if (0 <= nr < nh and 0 <= nc < nw and
                            self.prior[row, col] == new.prior[nr, nc]):
                        new.hit_positions[level*nh*nw+nr*nw+nc] = position
        new.observed_cells = int(np.count_nonzero(new.observed))
        new.occupied_height_voxels = int(np.count_nonzero(new.voxel_occupied))
        new.frames, new.last_stamp = self.frames, self.last_stamp
        new.observation_stamps, new.observation_anchors = self.observation_stamps, self.observation_anchors
        self.__dict__.update(new.__dict__)
        return preserved

    def grow_to_include(self, points, sensor_origin, step_m=5., max_cells=1_000_000):
        """Expand in whole cells, preserving all hit/miss and height memory."""
        if not math.isfinite(step_m) or step_m <= 0 or max_cells <= 0:
            raise ValueError('Invalid map growth limits')
        sensor = np.asarray(sensor_origin, dtype=float)
        if sensor.shape != (3,) or not np.isfinite(sensor).all():
            raise ValueError('Invalid sensor origin')
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        valid = np.isfinite(points).all(axis=1)
        points = points[valid]
        points = points[np.linalg.norm(points-sensor, axis=1) <= self.max_range]
        xy = np.vstack((points[:, :2], sensor[None, :2]))
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        dx, dy = xy[:, 0]-self.origin[0], xy[:, 1]-self.origin[1]
        cols = np.floor((c*dx+s*dy)/self.resolution).astype(np.int64)
        rows = np.floor((-s*dx+c*dy)/self.resolution).astype(np.int64)
        height, width = self.data.shape
        step = max(1, math.ceil(step_m/self.resolution))
        pad = lambda n: max(0, math.ceil(int(n)/step)*step)
        left, right = pad(-cols.min()), pad(cols.max()-width+1)
        bottom, top = pad(-rows.min()), pad(rows.max()-height+1)
        if not any((left, right, bottom, top)):
            return False
        new_shape = height+bottom+top, width+left+right
        if math.prod(new_shape) > max_cells:
            raise MemoryError('Map growth exceeds configured cell capacity')
        padding = ((bottom, top), (left, right))
        expanded = {}
        for name, unknown in (('prior', -1), ('data', -1), ('column_state', -1),
                              ('evidence', 0), ('observed', False),
                              ('observed_stamp', -math.inf), ('hit_stamp', -math.inf),
                              ('low_stamp', -math.inf), ('low_misses', 0), ('low_observation', 0),
                              ('low_mixed_anchors', False)):
            expanded[name] = np.pad(getattr(self, name), padding, constant_values=unknown)
        for name in ('voxel_evidence', 'voxel_occupied', 'voxel_observation',
                     'voxel_hit_observation', 'voxel_mixed_anchors'):
            field = getattr(self, name).reshape(self.height_bins, height, width)
            field = np.pad(field, ((0, 0), *padding), constant_values=0)
            expanded[name] = field.reshape(self.height_bins, -1)
        self.__dict__.update(expanded)
        self._through_observations.clear()
        nh, nw = new_shape
        self.hit_positions = {
            (voxel//(height*width))*nh*nw +
            ((voxel % (height*width))//width+bottom)*nw + voxel % width+left: position
            for voxel, position in self.hit_positions.items()}
        self.origin = (self.origin[0]-c*left*self.resolution+s*bottom*self.resolution,
                       self.origin[1]-s*left*self.resolution-c*bottom*self.resolution,
                       self.origin[2])
        return True

    def _indices(self, points):
        dx, dy = points[:, 0]-self.origin[0], points[:, 1]-self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        x = np.floor((c*dx+s*dy)/self.resolution).astype(int)
        y = np.floor((-s*dx+c*dy)/self.resolution).astype(int)
        h, w = self.data.shape
        return y*w+x, (x >= 0) & (x < w) & (y >= 0) & (y < h)

    def _clearance_columns(self, hits):
        # Endpoint/pose discretization is uncertain at cell boundaries. Do not
        # accumulate clearing immediately beside actual returns. This guard
        # applies to all obstacles, never expands occupied map cells, and goes
        # away when the physical object no longer supplies returns.
        h, w = self.data.shape
        ys, xs = np.divmod(hits, w)
        radius = math.ceil(self.ray_clearance/self.resolution)
        columns = []
        for dy in range(-radius, radius+1):
            for dx in range(-radius, radius+1):
                if math.hypot(dx, dy)*self.resolution > self.ray_clearance+1e-9:
                    continue
                x, y = xs+dx, ys+dy
                valid = (x >= 0) & (x < w) & (y >= 0) & (y < h)
                columns.append(y[valid]*w+x[valid])
        return np.unique(np.concatenate(columns))

    def _observed_removals(self, crossed, end_columns, end_heights, sensor, stamp, prior_free):
        """Withdraw a new obstacle on known free ground after independent through-rays."""
        size = self.data.size
        h, w = self.data.shape
        pending = {v: record for v, record in self._through_observations.items()
                   if stamp-record[0] <= 2.5}
        candidates = np.union1d(crossed, np.fromiter(pending, dtype=np.intp))
        candidates = candidates[self.voxel_occupied.ravel()[candidates]]
        self._through_observations = {}
        if not candidates.size:
            return candidates
        level, column = np.divmod(candidates, size)
        row, col = np.divmod(column, w)
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        dx, dy = sensor[0]-self.origin[0], sensor[1]-self.origin[1]
        nearby = np.hypot((col+.5)*self.resolution-(c*dx+s*dy),
                          (row+.5)*self.resolution-(-s*dx+c*dy)) <= 3.
        # Ignore incomplete endpoint neighbourhoods at the edge of the grid.
        pad = 1+math.ceil(self.ray_clearance/self.resolution)
        nearby &= (col >= pad) & (col < w-pad) & (row >= pad) & (row < h-pad)
        candidates, column, level = candidates[nearby], column[nearby], level[nearby]
        if not candidates.size:
            return candidates
        known = prior_free(column) if prior_free is not None else self.prior.ravel()[column] == 0
        candidates, column, level = candidates[known], column[known], level[known]
        if not candidates.size:
            return candidates

        # A return terminating in or near this volume contradicts clearance,
        # even if another beam traverses it. Include floor and overhead returns.
        # Sort by column and height to avoid allocating a second 3-D grid.
        zpad = 1+math.ceil(self.ray_clearance/self.height_resolution)
        stride = self.height_bins+2*zpad
        z = np.floor((end_heights-self.obstacle_height)/self.height_resolution).astype(np.int64)
        inside = (z >= -zpad) & (z < self.height_bins+zpad)
        ends = np.unique(end_columns[inside]*stride+z[inside]+zpad)
        clear = np.ones(candidates.size, bool)
        for dy in range(-pad, pad+1):
            for dx in range(-pad, pad+1):
                gap = math.hypot(max(0, abs(dx)-1), max(0, abs(dy)-1))*self.resolution
                if gap > self.ray_clearance+1e-9:
                    continue
                key = (column+dy*w+dx)*stride+level+zpad
                clear &= (np.searchsorted(ends, key-zpad) ==
                          np.searchsorted(ends, key+zpad, side='right'))
                if not clear.any():
                    return np.empty(0, dtype=np.intp)
        candidates = candidates[clear]
        seen = np.isin(candidates, crossed, assume_unique=True)
        removed = []
        for voxel, observed in zip(candidates.tolist(), seen.tolist()):
            first, count = pending.get(voxel, (stamp, 0))
            count += int(observed)
            if count == 3:
                removed.append(voxel)
            elif count:
                self._through_observations[voxel] = (first, count)
        return np.asarray(removed, dtype=np.intp)

    def integrate(self, points, sensor_origin, stamp, *, ground_plane=None, anchor_id=0, prior_free=None):
        """One independent observation per cell/voxel and unique scan stamp."""
        if not math.isfinite(stamp) or stamp <= self.last_stamp:
            return {'accepted': False, 'reason': 'duplicate_or_old_scan'}
        origin = np.asarray(sensor_origin, dtype=float)
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        if origin.shape != (3,) or not np.isfinite(origin).all():
            raise ValueError('Invalid sensor origin')
        _, inside = self._indices(origin[None, :])
        if not inside[0]:
            return {'accepted': False, 'reason': 'sensor_outside_seed_map'}
        relative = points-origin
        ranges = np.linalg.norm(relative, axis=1)
        valid = (np.isfinite(points).all(axis=1) & (ranges >= 0.6) &
                 (ranges <= self.max_range))
        points, relative, ranges = points[valid], relative[valid], ranges[valid]
        if not len(points):
            return {'accepted': False, 'reason': 'no_valid_returns'}
        plane = ground_plane
        if plane is None:
            plane = (estimate_ground(points, origin[:2], self.ground_z) if self.adaptive_ground
                     else GroundPlane(0., 0., self.ground_z, 0, 0, 0.))
        if plane is None:
            return {'accepted': False, 'reason': 'ground_plane_unavailable'}
        heights = plane.heights(points)
        # A measured endpoint above the navigation band still proves the
        # traversed part of its beam free. Keep the ray; only mark endpoints
        # inside the obstacle band below. Never extrapolate past a return.
        valid = heights >= -0.08
        points, relative, ranges = points[valid], relative[valid], ranges[valid]
        heights = heights[valid]
        if not len(points):
            return {'accepted': False, 'reason': 'no_valid_returns'}
        # Drop contradicted sensor returns before BOTH hit and free-ray
        # integration. Never reinterpret a rejected endpoint as free space.
        # Even a return omitted from marking cannot certify visibility behind it.
        end_columns, inside_ends = self._indices(points)
        end_columns, end_heights = end_columns[inside_ends], heights[inside_ends]
        noise = (near_ground_noise(points, plane, self.obstacle_height,
            band_max=self.near_ground_band_max,
            support_radius=self.near_ground_support_radius, heights=heights)
            if self.near_ground_filter else np.zeros(len(points), bool))
        noise_count = int(noise.sum())
        if noise_count:
            keep = ~noise
            points, relative, ranges, heights = points[keep], relative[keep], ranges[keep], heights[keep]
        if not len(points):
            return {'accepted': False, 'reason': 'no_supported_returns'}
        # Keep separate elevation rays. A far floor return and a near obstacle
        # at another elevation are both real observations, not one 2D laser ray.
        angle_step = min(self.resolution, self.height_resolution)/(4*self.max_range)
        azimuth = np.floor(np.arctan2(relative[:, 1], relative[:, 0]) / angle_step)
        horizontal = np.linalg.norm(relative[:, :2], axis=1)
        elevation = np.floor(np.arctan2(relative[:, 2], horizontal) / angle_step)
        # A stable sort keeps the nearest return first, including input-order ties.
        order = np.lexsort((ranges, elevation, azimuth))
        first = np.ones(len(order), dtype=bool)
        prev, curr = order[:-1], order[1:]
        first[1:] = (azimuth[prev] != azimuth[curr]) | (elevation[prev] != elevation[curr])
        nearest = order[first]
        points, relative, ranges, heights = points[nearest], relative[nearest], ranges[nearest], heights[nearest]
        columns, inside = self._indices(points)
        hit_mask = inside & (heights >= self.obstacle_height) & (heights <= self.max_height)
        hit_columns = np.unique(columns[hit_mask])
        clearing_guard = self._clearance_columns(hit_columns)
        levels = np.minimum(self.height_bins-1, np.floor(
            (heights[hit_mask]-self.obstacle_height)/self.height_resolution).astype(int))
        hit_voxels = np.unique(levels*self.data.size+columns[hit_mask])
        # Trace only the portion before a rising ray leaves the navigation
        # band. The real endpoint was already used for range validation and
        # angular visibility; the clipped point is never an obstacle hit.
        ray_relative, ray_ranges = relative, ranges
        origin_height = float(plane.heights(origin[None, :])[0])
        above = heights > self.max_height
        if origin_height < self.max_height and np.any(above):
            fraction = np.ones(len(points))
            fraction[above] = ((self.max_height-origin_height)/
                               (heights[above]-origin_height))
            ray_relative = relative*fraction[:, None]
            ray_ranges = ranges*fraction
        # Conservative subvoxel sampling: missed grazing cells get no evidence.
        # Samples never extend beyond an actual return. Endpoint voxels carrying
        # hits are removed below, including conflicting rays in the same scan.
        free_columns, free_voxels, backend = trace_free(self, ray_relative, ray_ranges, origin, plane)
        free_columns[clearing_guard] = False
        free_voxels[hit_voxels] = False
        misses = np.flatnonzero(free_columns)
        crossed = np.flatnonzero(free_voxels)
        occupied = self.voxel_occupied.ravel()
        removed = self._observed_removals(crossed[occupied[crossed]], end_columns,
            end_heights, origin, stamp, prior_free)
        guarded = np.zeros(self.data.size, bool)
        guarded[clearing_guard] = True
        voxel_misses = crossed[~guarded[crossed % self.data.size]]
        if removed.size:
            voxel_misses = np.union1d(voxel_misses, removed)
        observation = len(self.observation_stamps)
        if observation >= np.iinfo(np.uint32).max:
            raise OverflowError('Observation identifier capacity exceeded')
        self.observation_stamps.append(float(stamp))
        self.observation_anchors.append(int(anchor_id))
        voxels = self.voxel_evidence.ravel()
        voxels[voxel_misses] = np.maximum(-3, voxels[voxel_misses]-1)
        voxels[removed] = -3
        voxels[hit_voxels] = np.minimum(9, voxels[hit_voxels]+3)
        # Hit voxels were removed from the free mask above; both lists are unique.
        touched_voxels = np.concatenate((voxel_misses, hit_voxels))
        anchors = np.asarray(self.observation_anchors)
        previous = self.voxel_observation.ravel()[touched_voxels]
        self.voxel_mixed_anchors.ravel()[touched_voxels] |= (
            (previous != 0) & (anchors[previous] != anchor_id))
        self.voxel_observation.ravel()[touched_voxels] = observation
        self.voxel_hit_observation.ravel()[hit_voxels] = observation
        set_hits = touched_voxels[voxels[touched_voxels] >= 6]
        set_free = touched_voxels[voxels[touched_voxels] <= -3]
        self.occupied_height_voxels += len(set_hits) - np.count_nonzero(occupied[set_hits]) - np.count_nonzero(occupied[set_free])
        occupied[set_hits] = True
        occupied[set_free] = False
        hit_rows, hit_cols = np.divmod(hit_voxels % self.data.size, self.data.shape[1])
        hx, hy = (hit_cols+.5)*self.resolution, (hit_rows+.5)*self.resolution
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        self.hit_positions.update(zip(hit_voxels.tolist(), zip(
            self.origin[0]+c*hx-s*hy, self.origin[1]+s*hx+c*hy)))
        previous_hits = touched_voxels[self.voxel_hit_observation.ravel()[touched_voxels] != 0]
        for voxel in previous_hits[(voxels[previous_hits] <= 0) & ~occupied[previous_hits]]:
            self.hit_positions.pop(int(voxel), None)
        scores = self.evidence.ravel()
        scores[misses] = np.maximum(-6, scores[misses]-1)
        # Live obstacle returns are represented by height voxels only.
        # Also latching the unheighted column would keep a removed obstacle
        # occupied after every recorded height has been observed free, unless
        # a second beam happens to reach the floor in the same column.
        # Seed occupancy still requires actual low-ray evidence to clear.
        # The miss indices already own their data. Reuse the ray mask to gather
        # each affected column once, even when many heights touch it.
        touched_columns = free_columns
        touched_columns[hit_columns] = True
        touched = np.flatnonzero(touched_columns)
        self.observed_cells += len(touched) - np.count_nonzero(self.observed.ravel()[touched])
        self.observed.ravel()[touched] = True
        self.observed_stamp.ravel()[touched] = stamp
        self.hit_stamp.ravel()[hit_columns] = stamp
        self.low_stamp.ravel()[misses] = stamp
        previous = self.low_observation.ravel()[misses]
        self.low_mixed_anchors.ravel()[misses] |= (previous != 0) & (anchors[previous] != anchor_id)
        self.low_observation.ravel()[misses] = observation
        low_misses = self.low_misses.ravel()
        low_misses[misses] = np.minimum(9, low_misses[misses]+1)
        low_misses[hit_columns] = 0
        state = self.column_state.ravel()
        state[touched[scores[touched] <= -3]] = 0
        state[touched[scores[touched] >= 6]] = 100
        touched_columns[touched_voxels % self.data.size] = True
        dirty = np.flatnonzero(touched_columns)
        previous = self.data.ravel()[dirty].copy()
        self.data.ravel()[dirty] = self.column_state.ravel()[dirty]
        occupied_columns = np.any(self.voxel_occupied.reshape(self.height_bins, -1)[:, dirty], axis=0)
        self.data.ravel()[dirty[occupied_columns]] = 100
        self.last_touched = dirty
        self.frames += 1
        self.last_stamp = stamp
        return {'accepted': True, 'rays': len(points), 'ray_backend': backend, 'free_evidence': len(misses),
                'hit_evidence': len(hit_columns), 'voxel_free_evidence': len(voxel_misses),
                'ground_plane': plane.summary(), 'cleared_transient_voxels': int(removed.size),
                'near_ground_filter_enabled': self.near_ground_filter,
                'near_ground_noise_rejected': noise_count,
                'changed_cells': int(np.count_nonzero(previous != self.data.ravel()[dirty]))}

    def statistics(self):
        unknown, seed_occupied = self.prior == -1, self.prior >= 65
        return {'accepted_scans': self.frames,
                'seed_unknown_cells': int(np.count_nonzero(unknown)),
                'unknown_cells': int(np.count_nonzero(self.data == -1)),
                'completed_free_cells': int(np.count_nonzero(unknown & (self.data == 0))),
                'completed_occupied_cells': int(np.count_nonzero(unknown & (self.data >= 65))),
                'seed_known_cells_changed': int(np.count_nonzero(~unknown & (self.data != self.prior))),
                'cleared_seed_obstacle_cells': int(np.count_nonzero(seed_occupied & (self.data == 0))),
                'new_obstacles_on_seed_free_cells': int(np.count_nonzero(
                    (self.prior >= 0) & (self.prior < 65) & (self.data >= 65))),
                'observed_cells': self.observed_cells,
                'occupied_height_voxels': self.occupied_height_voxels}
