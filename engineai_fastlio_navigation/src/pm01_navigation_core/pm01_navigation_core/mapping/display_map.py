"""Publish a bandwidth-limited RViz view of the latest completed navigation grid."""
from array import array
import time

import numpy as np
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile


def changed_bounds(previous, current, width):
    changed = (np.frombuffer(previous, dtype=np.int8) !=
               np.frombuffer(current, dtype=np.int8)).reshape(-1, width)
    rows = np.flatnonzero(changed.any(axis=1))
    if not rows.size:
        return None
    cols = np.flatnonzero(changed.any(axis=0))
    return int(cols[0]), int(rows[0]), int(cols[-1] + 1), int(rows[-1] + 1)


class DisplayMap:
    def __init__(self, node):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.full = node.create_publisher(OccupancyGrid, '/pm01/display_map', qos)
        self.patches = node.create_publisher(OccupancyGridUpdate, '/pm01/display_map_updates', 5)
        self.readers = (0, 0)
        self.previous = None
        self.bounds = None
        self.full_time = 0.

    def update(self, msg):
        readers = self.full.get_subscription_count(), self.patches.get_subscription_count()
        joined = any(new > old for new, old in zip(readers, self.readers))
        self.readers = readers
        if msg is None or not any(readers):
            self.previous = self.bounds = None
            return
        old = self.previous
        now = time.monotonic()
        # A fresh full grid also repairs an update missed during DDS discovery.
        # Humble RViz applies the full map and patches on separate subscriptions.
        # A delayed patch can arrive after a geometry change even on reliable DDS.
        # Refresh an idle view sparsely so that such a patch cannot persist.
        refresh = now - self.full_time >= (10. if self.bounds is not None else 30.)
        same_geometry = (old is not None and old.header.frame_id == msg.header.frame_id
                         and old.info.width == msg.info.width and old.info.height == msg.info.height
                         and old.info.resolution == msg.info.resolution and old.info.origin == msg.info.origin)
        if same_geometry and not joined and not refresh:
            if old.data is msg.data:
                return
            delta = changed_bounds(old.data, msg.data, msg.info.width)
            self.previous = msg
            if delta is None:
                return
            left, top, right, bottom = delta
            if self.bounds:
                x0, y0, x1, y1 = self.bounds
                left, top = min(left, x0), min(top, y0)
                right, bottom = max(right, x1), max(bottom, y1)
            # Each patch includes all cells touched since the last full grid,
            # including cells that subsequently returned to free or unknown.
            if readers[1] and (right-left)*(bottom-top) < len(msg.data)//2:
                patch = OccupancyGridUpdate()
                patch.header = msg.header
                patch.x, patch.y = left, top
                patch.width, patch.height = right-left, bottom-top
                grid = np.frombuffer(msg.data, dtype=np.int8).reshape(-1, msg.info.width)
                data = array('b')
                data.frombytes(grid[top:bottom, left:right].tobytes())
                patch.data = data
                self.patches.publish(patch)
                self.bounds = left, top, right, bottom
                return
        self.full.publish(msg)
        self.previous, self.bounds, self.full_time = msg, None, now
