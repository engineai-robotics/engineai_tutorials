#!/usr/bin/env python3
"""Build a fresh session map or update an explicitly supplied prior using lidar."""
from array import array
from collections import deque
from copy import deepcopy
import datetime
import hashlib
import json
import math
import threading
from pathlib import Path
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import OccupancyGrid
from pm01_navigation_core.mapping.display_map import DisplayMap
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from pm01_navigation_core.mapping.online_occupancy import empty_grid
from pm01_navigation_core.mapping.continuous_occupancy import ContinuousOccupancy
from pm01_navigation_core.localization.map_localization_health import (
    local_observation_support, localization_support, observation_health_current)
from pm01_navigation_core.pointcloud import points_array
from pm01_navigation_core.geometry import rotation
from pm01_navigation_core.ground.ground_model import GroundInbox, height_at, transform_plane
from pm01_navigation_core.localization.slam_updates import SlamUpdate, SnapshotInbox, MapEventInbox
from pm01_navigation_core.localization.map_alignment import Pose, compose, map_to_odom


def cloud_stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class OnlineNavigationMap(Node):
    def __init__(self, **kwargs):
        super().__init__('online_navigation_map', **kwargs)
        defaults = {'session_id': '', 'enabled': True, 'seed_topic': '/map', 'output_topic': '/navigation_map',
                    'cloud_topic': '/livox/points', 'ground_z': 0.0,
                    'obstacle_height': 0.05, 'max_height': 1.8, 'max_range': 12.0,
                    'update_frequency': 2.0, 'max_data_age': 1.0, 'map_observation_timeout': 2.5,
                    'height_resolution': 0.10, 'ray_clearance': 0.15, 'adaptive_ground': False,
                    'near_ground_filter': False, 'near_ground_band_max': .06,
                    'near_ground_support_radius': .20,
                    'min_sensor_height': 0.70, 'max_sensor_height': 1.50,
                    'save_root': str(Path.home()/'.local/share/pm01_navigation/maps'),
                    'fresh_map': False, 'prior_alignment_mode': 'map_matching', 'dynamic_seed': False,
                    'verify_saved_alignment': False, 'extend_saved_map': False,
                    'map_resolution': 0.1, 'initial_map_size_m': 30.,
                    'map_growth_step_m': 5., 'max_map_cells': 1_000_000,
                    'use_shared_ground': False, 'ground_model_topic': '/pm01/ground_plane_status'}
        self.declare_parameters('', list(defaults.items()))
        self.config = {k: self.get_parameter(k).value for k in defaults}
        depth = self.declare_parameter('cloud_history_depth', 1).value
        cloud_age = self.declare_parameter('max_cloud_age', self.config['max_data_age']).value
        if not 1 <= depth <= 32 or not math.isfinite(cloud_age) or cloud_age <= 0:
            raise ValueError('Invalid cloud history depth (1–32) or maximum cloud age')
        self.max_cloud_age_ns = round(cloud_age * 1_000_000_000)
        if self.config['prior_alignment_mode'] != 'map_matching' or self.config['fresh_map']:
            raise ValueError('Use the SLAM/AMCL navigation launch for mapping and localization')
        if (self.config['update_frequency'] <= 0 or self.config['max_data_age'] <= 0 or
                self.config['seed_topic'] == self.config['output_topic']):
            raise ValueError('Invalid update frequency, age or map topics')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(OccupancyGrid, self.config['output_topic'], qos)
        self.last_map_message = None
        self.display_map = DisplayMap(self)
        # The display only reads a completed, immutable message. No fusion lock
        # or extra full-map subscription is needed to compute its updates.
        self.display_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(1., self.publish_display, callback_group=self.display_group)
        self.prepared_pub = self.create_publisher(DiagnosticArray, '/pm01/prepared_map', qos)
        self.map_token = None
        self.published_map_token = None
        self.last_prepared_identity = None
        self.status_publisher = self.create_publisher(
            DiagnosticArray, '/pm01/map_update_status', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.ground = GroundInbox(self.config['max_data_age'])
        self.completion = None
        self.seed = None
        self.seed_hash = None
        self.slam_snapshots = SnapshotInbox()
        self.slam_snapshot = None
        self.pending_snapshot = None
        self.collecting_snapshots = False
        self.graph_anchors = {}
        self.anchor_arrivals = {}
        self.loop_timing = {}
        self.applied_alignments = deque(maxlen=64)
        self.saved_identity = self.saved_since_ns = None
        self.saved_alignments = deque(maxlen=12)
        self.saved_reference = self.next_reference = None
        self.pending = deque(maxlen=depth)
        self.inbox_lock = threading.Lock()
        self.inbox = MapEventInbox()
        self.incoming_clouds = deque(maxlen=depth)
        self.inbox_overflows = 0
        self.io_group = MutuallyExclusiveCallbackGroup()
        self.received_health = {}
        self.received_lio_history = deque(maxlen=8)
        self.applied_lio_history = deque(maxlen=8)
        self.received_alignment = None
        self.completed_snapshot = None
        self.completed_statistics = {}
        self.completed_geometry = {}
        self.health = {}
        self.health_modes = {}
        self.manual_revision = None
        self.alignment_epoch = None
        self.alignment_optimization_revision = None
        self.lio_epoch = None
        self.lio_publisher_gid = None
        self.last_lio_publisher_check = -math.inf
        self.last_processed_ns = -1
        self.last_correction = None
        self.correction_resets = 0
        self.latched_error = None
        self.reason = 'waiting_for_seed'
        self.last_observation = {}
        self.last_successful_update_stamp = None
        self.last_successful_update_monotonic = None
        self.last_successful_observation_stamp = None
        self.last_successful_snapshot = None
        self.rejected = {}
        self.create_subscription(OccupancyGrid, self.config['seed_topic'], lambda msg: self.receive('seed', msg), qos, callback_group=self.io_group)
        if self.config['dynamic_seed']:
            self.create_subscription(String, '/pm01/slam_map_revision', lambda msg: self.receive('revision', msg),
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=self.io_group)
        if self.config['dynamic_seed'] or self.config['extend_saved_map']:
            self.create_subscription(String, '/pm01/slam_graph_anchors', lambda msg: self.receive('anchors', msg), qos, callback_group=self.io_group)
        if self.config['extend_saved_map']:
            self.saved_ack = self.create_publisher(String, '/pm01/saved_map_applied', qos)
            self.create_subscription(String, '/pm01/saved_graph_reference', lambda msg: self.receive('saved_reference', msg),
                                     qos, callback_group=self.io_group)
        self.create_subscription(PointCloud2, self.config['cloud_topic'], lambda msg: self.receive('cloud', msg),
                                 qos_profile_sensor_data, callback_group=self.io_group)
        if self.config['use_shared_ground']:
            self.create_subscription(DiagnosticArray, self.config['ground_model_topic'],
                                     lambda msg: self.receive('ground', msg), qos_profile_sensor_data, callback_group=self.io_group)
        self.health_topics = ('/lio/status', '/pm01/localization_status')
        for topic in self.health_topics:
            self.create_subscription(DiagnosticArray, topic,
                                     lambda msg, topic=topic: self.receive(topic, msg),
                                     qos_profile_sensor_data, callback_group=self.io_group)
        # A fusion pass must not hold the default group used by the ROS clock.
        self.fusion_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(1/self.config['update_frequency'], self.update, callback_group=self.fusion_group)
        self.create_timer(.2, self.publish_status, callback_group=self.io_group)
        self.save_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, '/pm01/save_navigation_map', self.save, callback_group=self.save_group)

    def receive(self, kind, msg):
        if kind in self.health_topics:
            stamp_ns = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
            valid = bool(msg.status)
            for status in msg.status:
                level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
                values = {v.key: v.value for v in status.values}
                support = (local_observation_support(level, status.message, values) if kind == '/lio/status'
                           else localization_support(kind, level, status.message, values))
                valid &= support != 'unsupported'
                if kind == '/pm01/localization_status':
                    if self.config['verify_saved_alignment']:
                        fix = self.saved_fix(values) if valid else None
                        self.received_alignment = fix[:3] if fix else None
                        valid &= fix is not None
                    else:
                        try:
                            self.received_alignment = (json.loads(values['epoch']), int(values['optimization_revision']))
                        except (KeyError, ValueError, TypeError):
                            self.received_alignment = None
            with self.inbox_lock:
                self.received_health[kind] = (time.monotonic(), stamp_ns, valid)
                if kind == '/lio/status':
                    if self.received_lio_history and stamp_ns < self.received_lio_history[-1][1] - 1_000_000_000:
                        self.received_lio_history.clear()
                    self.received_lio_history.append(self.received_health[kind])
        with self.inbox_lock:
            if kind == 'cloud':
                self.incoming_clouds.append(msg)
            else:
                self.inbox_overflows += self.inbox.append((kind, msg, time.monotonic()))

    def receive_pending(self):
        with self.inbox_lock:
            events = self.inbox.drain()
        handlers = {'seed': self.on_seed, 'revision': self.on_map_revision,
                    'ground': self.on_ground, 'saved_reference': self.on_saved_reference}
        self.collecting_snapshots = True
        try:
            for kind, msg, received in events:
                if kind == 'anchors':
                    self.on_graph_anchors(msg, received)
                elif kind in handlers:
                    handlers[kind](msg)
                else:
                    self.diagnostics(kind, msg, received)
        finally:
            self.collecting_snapshots = False
        # Graph anchor tables contain absolute poses for every accepted scan.
        # Rebuild once from the latest joined snapshot, skipping superseded
        # intermediate rasters without replaying all their optimizations.
        if self.pending_snapshot is not None:
            self.adopt_snapshot(self.pending_snapshot)
        if self.next_reference is not None and self.completion is not None:
            self.apply_saved_reference()
        # A rebase can outlast a cloud's age budget. Refresh input state after
        # it completes, without recursively processing another map backlog.
        with self.inbox_lock:
            events = self.inbox.drain({'ground', *self.health_topics})
        for kind, msg, received in events:
            if kind in handlers:
                handlers[kind](msg)
            else:
                self.diagnostics(kind, msg, received)
        with self.inbox_lock:
            clouds = tuple(self.incoming_clouds)
            self.incoming_clouds.clear()
        if clouds:
            if self.pending.maxlen == 1:
                self.pending.append(clouds[-1])
            else:
                # Arrival order can differ from measurement order. Keep only the
                # newest distinct candidates, not a backlog of frames to fuse.
                by_stamp = {cloud_stamp_ns(m): m for m in (*self.pending, *clouds)}
                self.pending.clear()
                self.pending.extend(by_stamp[t] for t in sorted(by_stamp)[-self.pending.maxlen:]
                                    if t > self.last_processed_ns)

    def snapshot_statistics(self):
        if self.completion is not None:
            self.completed_statistics = self.completion.statistics()
            self.completed_geometry = {'map_width': self.completion.data.shape[1],
                'map_height': self.completion.data.shape[0],
                'map_resolution': self.completion.resolution, 'map_origin': self.completion.origin}

    def on_seed(self, msg):
        if not self.config['dynamic_seed']:
            self.seed_map(msg)
            return
        try:
            self.adopt_snapshot(self.slam_snapshots.map(
                msg.header.stamp.sec*10**9+msg.header.stamp.nanosec, msg))
        except ValueError as exc:
            self.reject('invalid_map_revision')
            self.get_logger().warning(str(exc), throttle_duration_sec=5.)

    def on_map_revision(self, msg):
        try:
            self.adopt_snapshot(self.slam_snapshots.update(SlamUpdate.parse(msg.data)))
        except (ValueError, TypeError, KeyError) as exc:
            self.reject('invalid_map_metadata')
            self.get_logger().warning(str(exc), throttle_duration_sec=5.)

    def on_graph_anchors(self, msg, received=None):
        try:
            data = json.loads(msg.data)
            if data.get('schema') != 1 or data.get('backend') != 'pm01-slam-2.6.10':
                raise ValueError('Unsupported graph anchor metadata')
            key = (str(data['epoch']), int(data['optimization_revision']))
            anchors = {}
            for item in data['anchors']:
                anchor, pose = int(item['id']), tuple(item['pose'])
                if anchor < 0 or anchor in anchors or len(pose) != 3 or not np.isfinite(pose).all():
                    raise ValueError('Invalid graph anchor pose')
                anchors[anchor] = pose
            self.graph_anchors[key] = anchors
            self.anchor_arrivals.setdefault(key, time.monotonic() if received is None else received)
            while len(self.graph_anchors) > 4:
                oldest = next(iter(self.graph_anchors))
                del self.graph_anchors[oldest], self.anchor_arrivals[oldest]
            if self.pending_snapshot is not None:
                self.adopt_snapshot(self.pending_snapshot)
        except (ValueError, TypeError, KeyError) as exc:
            self.reject('invalid_map_metadata')
            self.get_logger().warning(str(exc), throttle_duration_sec=5.)

    def adopt_snapshot(self, snapshot):
        if snapshot is None:
            return
        msg, update = snapshot
        if self.slam_snapshot is not None and update.revision <= self.slam_snapshot.revision:
            return
        if (self.pending_snapshot is not None and
                update.revision < self.pending_snapshot[1].revision):
            return
        if self.collecting_snapshots:
            self.pending_snapshot = snapshot
            return
        changed = (self.slam_snapshot is not None and
                   update.optimization_revision != self.slam_snapshot.optimization_revision)
        key = (update.epoch, update.optimization_revision)
        if update.optimization_revision and key not in self.graph_anchors:
            self.pending_snapshot = snapshot
            self.reason = 'waiting_for_graph_anchors'
            return
        optimized = self.graph_anchors.get(key) if changed else None
        started = time.monotonic()
        previous_token = self.map_token
        if self.last_prepared_identity != key:
            self.map_token = update.stamp_ns
        self.seed_map(msg, update.correction, optimized_anchors=optimized)
        if self.latched_error is not None or self.completion is None:
            self.map_token = previous_token
            return
        self.slam_snapshot = update
        if self.last_prepared_identity != key:
            self.last_prepared_identity = key
            # Reprojection moved the actual accepted evidence, preserving its original age.
            if changed and self.last_successful_observation_stamp is not None:
                self.last_successful_snapshot = key
            status = DiagnosticStatus(name='pm01/prepared_map', message='prepared')
            status.values = [KeyValue(key=k, value=str(v)) for k,v in {
                'session_id': self.config['session_id'], 'epoch': key[0],
                'optimization_revision': key[1], 'token': self.map_token,
                'resolution': self.completion.resolution}.items()]
            self.prepared_pub.publish(DiagnosticArray(header=msg.header, status=[status]))
        if optimized is not None:
            published = time.monotonic()
            reprojected = self.completion.reproject_wall_sec
            self.loop_timing = {
                'loop_epoch': update.epoch, 'loop_revision': update.optimization_revision,
                'loop_wait_for_map_sec': started-self.anchor_arrivals.get(key, started),
                'loop_reproject_sec': reprojected,
                'loop_map_publish_sec': max(0., published-started-reprojected),
                'loop_map_published_monotonic_sec': published}

        if update.anchor_id >= 0:
            self.completion.register_anchor(update.anchor_id, update.anchor_pose)
        self.pending_snapshot = None

    def seed_map(self, msg, correction=None, *, optimized_anchors=None):
        if self.latched_error == 'seed_changed_restart_required':
            return
        try:
            if (msg.header.frame_id != 'map' or msg.info.width*msg.info.height != len(msg.data)
                    or not msg.info.width or not msg.info.height):
                raise ValueError('Expected a complete seed grid in map frame')
            q = msg.info.origin.orientation
            if abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
                raise ValueError('Seed map must have a horizontal origin')
            yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
            if msg.info.width*msg.info.height > self.config['max_map_cells']:
                raise ValueError('Seed exceeds configured map capacity')
            if self.latched_error in ('invalid_seed', 'map_capacity_exceeded'):
                self.latched_error = None
            digest = hashlib.sha256(np.asarray(msg.data, dtype=np.int8).tobytes()).hexdigest()
            if self.seed is not None:
                if not self.config['dynamic_seed']:
                    # map_server refreshes map_load_time when it reloads the same saved map.
                    previous, current = self.seed.info, msg.info
                    if (digest != self.seed_hash or correction is not None
                            or current.width != previous.width or current.height != previous.height
                            or current.resolution != previous.resolution or current.origin != previous.origin):
                        self.latched_error = 'seed_changed_restart_required'
                    return
                if digest != self.seed_hash or msg.info != self.seed.info or correction is not None:
                    self.completion.rebase(np.asarray(msg.data).reshape(msg.info.height, msg.info.width),
                        msg.info.resolution, (msg.info.origin.position.x, msg.info.origin.position.y, yaw),
                        msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
                        map_from_odom=correction, optimized_anchors=optimized_anchors)
                    self.seed, self.seed_hash = deepcopy(msg), digest
                    self.publish_map()
                return
            self.seed, self.seed_hash = deepcopy(msg), digest
            self.reset_completion()
            if correction is not None:
                self.completion.project(correction)
            self.pending.clear()
            self.publish_map()
            self.get_logger().info('Seed loaded; updating '+self.config['output_topic'])
        except Exception as exc:
            self.latched_error = 'invalid_seed'
            self.get_logger().error(str(exc))

    def reset_completion(self):
        self.completed_snapshot = None
        self.published_grid = None
        self.last_map_message = None
        self.completed_statistics = {}
        self.completed_geometry = {}
        self.last_observation = {}
        self.last_successful_update_stamp = None
        self.last_successful_update_monotonic = None
        self.last_successful_observation_stamp = None
        self.last_successful_snapshot = None
        msg = self.seed
        q = msg.info.origin.orientation
        yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
        self.completion = ContinuousOccupancy(
            np.array(msg.data).reshape(msg.info.height, msg.info.width),
            msg.info.resolution,
            (msg.info.origin.position.x, msg.info.origin.position.y, yaw),
            initial_size=self.config['initial_map_size_m'], max_cells=self.config['max_map_cells'],
            growth_step=self.config['map_growth_step_m'],
            require_anchors=self.config['dynamic_seed'] or self.config['extend_saved_map'],
            **{k: self.config[k] for k in ('ground_z', 'obstacle_height', 'max_height', 'max_range',
                'height_resolution', 'ray_clearance', 'adaptive_ground',
                'near_ground_filter', 'near_ground_band_max', 'near_ground_support_radius')})

    def saved_fix(self, values):
        try:
            if (values.get('mode') != '"amcl"' or values.get('matched') != 'true' or
                    json.loads(values['session_id']) != self.config['session_id']):
                return None
            epoch = json.loads(values['epoch'])
            generation, since, stamp = (int(values[k]) for k in
                ('saved_map_generation', 'saved_valid_from_ns', 'saved_scan_ns'))
            pose = tuple(json.loads(values['saved_map_from_odom']))
            if (isinstance(epoch, str) and epoch and generation > 0 and 0 < since <= stamp and
                    len(pose) == 4 and np.isfinite(pose).all()):
                fix = (epoch, generation, since, stamp, pose)
                if self.config.get('extend_saved_map'):
                    graph = json.loads(values['saved_graph_epoch'])
                    revision, anchor = int(values['saved_graph_revision']), int(values['saved_graph_anchor'])
                    anchor_pose = tuple(json.loads(values['saved_graph_anchor_pose']))
                    if (not graph or min(revision, anchor) < 0 or len(anchor_pose) != 3 or
                            not np.isfinite(anchor_pose).all()):
                        return None
                    fix += (graph, revision, anchor, anchor_pose)
                return fix
        except (KeyError, ValueError, TypeError, OverflowError):
            pass
        return None

    def adopt_saved_fix(self, fix):
        if fix and self.config.get('extend_saved_map') and (
                self.saved_reference is None or (fix[5], fix[1], fix[6]) != self.saved_reference[:3]):
            fix = None
        if fix is None:
            self.saved_since_ns = None
            self.saved_alignments.clear()
            return
        identity, since, record = fix[:2], fix[2], fix[3:]
        if identity != self.saved_identity or since != self.saved_since_ns:
            self.saved_alignments.clear()
            if (not self.config.get('extend_saved_map') and self.saved_identity is not None and
                    self.saved_identity != identity and self.seed is not None):
                # Only the live overlay belongs to the previous localization.
                self.reset_completion()
                self.publish_map()
            self.saved_identity, self.saved_since_ns = identity, since
        if not self.saved_alignments or record[0] > self.saved_alignments[-1][0]:
            self.saved_alignments.append(record)

    def on_saved_reference(self, msg):
        try:
            data = json.loads(msg.data)
            if data['session'] != self.config['session_id']:
                return
            epoch, seq, opt = data['epoch'], data['sequence'], data['optimization']
            if not isinstance(epoch, str) or not epoch or type(seq) is not int or type(opt) is not int or seq < 1 or opt < 0:
                return
            if len(data['map_from_graph']) != 3:
                return
            ref = Pose(*data['map_from_graph'])
            previous = self.next_reference or self.saved_reference
            if previous and seq <= previous[1]:
                return
            self.next_reference = (epoch, seq, opt, ref)
        except (KeyError, ValueError, TypeError):
            self.reject('invalid_saved_graph_reference')

    def apply_saved_reference(self):
        epoch, seq, opt, ref = self.next_reference
        previous = self.saved_reference
        if previous and previous[0] == epoch and self.completion.anchors:
            old_graph = map_to_odom(Pose(0., 0., 0.), previous[3])
            optimized = None
            if previous[2] != opt:
                optimized = self.graph_anchors.get((epoch, opt))
                if optimized is None or not self.completion.anchors.keys() <= optimized.keys():
                    self.reason = 'waiting_for_graph_anchors'
                    return
            revised = {}
            for anchor, pose in self.completion.anchors.items():
                local = Pose(*optimized[anchor]) if optimized is not None else compose(old_graph, Pose(*pose))
                target = compose(ref, local)
                revised[anchor] = (target.x, target.y, target.yaw)
            info = self.seed.info
            q = info.origin.orientation
            origin = (info.origin.position.x, info.origin.position.y, 2*math.atan2(q.z, q.w))
            if any(not np.allclose(p, self.completion.anchors[a], atol=1e-9, rtol=0)
                   for a, p in revised.items()):
                try:
                    self.completion.rebase(np.asarray(self.seed.data).reshape(info.height, info.width),
                                           info.resolution, origin, optimized_anchors=revised)
                except (ValueError, MemoryError, OverflowError) as exc:
                    self.reject('saved_map_reprojection_failed')
                    self.get_logger().warning(str(exc), throttle_duration_sec=5.)
                    return
        elif previous and previous[0] != epoch:
            self.reset_completion()
        self.saved_reference, self.next_reference = self.next_reference, None
        self.adopt_saved_fix(None)
        self.last_successful_snapshot = None
        self.map_token = self.get_clock().now().nanoseconds
        self.publish_map()
        self.saved_ack.publish(String(data=json.dumps(dict(session=self.config['session_id'], epoch=epoch,
                                                           sequence=seq, optimization=opt, token=self.map_token))))

    def diagnostics(self, topic, msg, received=None):
        ok = bool(msg.status)
        modes = []
        for s in msg.status:
            level = s.level[0] if isinstance(s.level, bytes) else int(s.level)
            values = {v.key: v.value for v in s.values}
            if topic == '/pm01/localization_status':
                if self.config['verify_saved_alignment']:
                    fix = self.saved_fix(values) if level == 0 else None
                    self.adopt_saved_fix(fix)
                    ok &= fix is not None
                self.alignment_epoch = self.alignment_optimization_revision = None
                try:
                    epoch = json.loads(values.get('epoch', 'null'))
                    optimized = json.loads(values.get('optimization_revision', 'null'))
                    if (isinstance(epoch, str) and epoch and type(optimized) is int and optimized >= 0):
                        self.alignment_epoch, self.alignment_optimization_revision = epoch, optimized
                except (TypeError, ValueError):
                    pass
                try:
                    decoded = {k: json.loads(v) for k, v in values.items()}
                    correction = decoded.get('map_from_odom')
                    anchor = decoded.get('anchor_id')
                    pose = decoded.get('anchor_pose')
                    source = decoded.get('correction_source_stamp')
                    if (decoded.get('mode') == 'slam' and correction is not None and len(correction) == 4 and
                            pose is not None and len(pose) == 3 and type(anchor) is int and anchor >= 0 and
                            source is not None and np.isfinite([source, *correction, *pose]).all() and
                            self.alignment_epoch is not None):
                        record = (float(source), self.alignment_epoch, self.alignment_optimization_revision,
                                  int(decoded['revision']), anchor, tuple(pose), tuple(correction))
                        if not self.applied_alignments or self.applied_alignments[-1] != record:
                            self.applied_alignments.append(record)
                except (TypeError, ValueError, KeyError):
                    pass
                revision = (values.get('epoch'), values.get('revision'))
                if revision != self.manual_revision:
                    self.manual_revision = revision
                    # Ordinary accepted alignment updates apply only to new
                    # observations; historical map-frame evidence stays fixed.
            if topic == '/lio/status':
                epoch = values.get('epoch') or values.get('session_id')
                previous = self.health.get(topic)
                stamp_ns = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
                changed = epoch is not None and self.lio_epoch is not None and epoch != self.lio_epoch
                rewound = previous is not None and stamp_ns < previous[1] - 1_000_000_000
                replaced = False
                if time.monotonic()-self.last_lio_publisher_check >= .5:
                    self.last_lio_publisher_check = time.monotonic()
                    publishers = self.get_publishers_info_by_topic('/lio/status')
                    if len(publishers) == 1:
                        gid = tuple(publishers[0].endpoint_gid)
                        replaced = self.lio_publisher_gid is not None and gid != self.lio_publisher_gid
                        self.lio_publisher_gid = gid
                if (changed or rewound or replaced) and self.seed is not None:
                    self.reset_completion()
                    self.pending.clear()
                    with self.inbox_lock:
                        self.incoming_clouds.clear()
                    self.last_processed_ns = -1
                    self.last_correction = None
                    self.correction_resets += 1
                if epoch is not None:
                    self.lio_epoch = epoch
            mode = (local_observation_support(level, s.message, values) if topic == '/lio/status'
                    else localization_support(topic, level, s.message, values))
            modes.append(mode)
            ok &= mode != 'unsupported'
        self.health_modes[topic] = modes
        stamp_ns = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        self.health[topic] = (time.monotonic() if received is None else received, stamp_ns, ok)
        if topic == '/lio/status':
            if self.applied_lio_history and stamp_ns < self.applied_lio_history[-1][1] - 1_000_000_000:
                self.applied_lio_history.clear()
            self.applied_lio_history.append(self.health[topic])

    def observation_eligibility(self, now_ns, received_now, live=False):
        """Local sensing and map alignment must each be usable, independently."""
        with self.inbox_lock:
            health = dict(self.received_health if live else self.health)
            history = tuple(self.received_lio_history if live else self.applied_lio_history)
            alignment_identity = self.received_alignment
        # A newer measurement may arrive before the local clock callback. Keep
        # the prior still-current result until that measurement's time is valid.
        # A rejected estimator result takes effect immediately.
        if history and history[-1][2]:
            health['/lio/status'] = next((h for h in reversed(history) if h[1] <= now_ns + 50_000_000), None)
        received_now = max(received_now, time.monotonic())
        local, alignment = (observation_health_current(health.get(topic), now_ns,
                            received_now, 2.5 if topic == '/pm01/localization_status' else self.config['max_data_age'],
                            future_tolerance=.2 if topic == '/pm01/localization_status' else .05)
                            for topic in self.health_topics)
        if self.config['dynamic_seed']:
            # Ordinary scan revisions need not match a periodically published
            # map. A graph optimization changes coordinates, so its map and TF
            # must belong to the same epoch and optimization before any writes.
            alignment &= (self.slam_snapshot is not None and
                          self.snapshot_identity() == (alignment_identity if live else
                              (self.alignment_epoch, self.alignment_optimization_revision)))
        elif self.config['verify_saved_alignment']:
            alignment &= bool(self.saved_alignments and self.saved_since_ns is not None and
                              (not live or alignment_identity == (*self.saved_identity, self.saved_since_ns)))
        return local, bool(alignment)

    def snapshot_identity(self):
        if self.config['verify_saved_alignment']:
            return ((*self.saved_identity, self.saved_since_ns)
                    if self.saved_identity is not None and self.saved_since_ns is not None else None)
        return (None if self.slam_snapshot is None else
                (self.slam_snapshot.epoch, self.slam_snapshot.optimization_revision))

    def reject(self, reason):
        self.reason = reason
        self.rejected[reason] = self.rejected.get(reason, 0)+1

    def on_ground(self, msg):
        if not msg.status:
            return
        status = msg.status[0]
        level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
        self.ground.receive(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
                            msg.header.frame_id, level, {v.key: v.value for v in status.values})

    def update(self):
        self.receive_pending()
        update_began = time.monotonic()
        if self.completion is None:
            return
        if not self.config['enabled']:
            self.reason = 'updates_disabled'
            return
        if self.latched_error:
            self.reject(self.latched_error)
            return
        now_ns = self.get_clock().now().nanoseconds
        now = now_ns * 1e-9
        local_usable, alignment_usable = self.observation_eligibility(now_ns, update_began)
        if not local_usable:
            self.reject('local_observation_unhealthy_or_stale')
            return
        if not alignment_usable:
            self.reject('map_alignment_unhealthy_or_stale')
            return
        if not self.pending:
            self.reject('waiting_for_cloud')
            return
        # Look for the newest cloud whose exact timestamp has TF coverage.
        chosen = None
        for msg in reversed(self.pending):
            stamp_ns = cloud_stamp_ns(msg)
            if stamp_ns <= self.last_processed_ns or not 0 <= now_ns - stamp_ns <= self.max_cloud_age_ns:
                continue
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            try:
                when = rclpy.time.Time.from_msg(msg.header.stamp)
                anchor_id = 0
                applied_correction = None
                if self.slam_snapshot is not None:
                    eligible = [v for v in self.applied_alignments if v[0] <= stamp and
                                (v[1], v[2]) == self.snapshot_identity()]
                    if not eligible:
                        continue
                    alignment = max(eligible, key=lambda v: (v[0], v[3]))
                    anchor_id, anchor_pose, applied_correction = alignment[4:]
                    self.completion.register_anchor(anchor_id, anchor_pose)
                elif self.config['verify_saved_alignment']:
                    record = next((v for v in reversed(self.saved_alignments)
                                   if 0 <= stamp_ns-v[0] <= self.max_cloud_age_ns), None)
                    if record is None:
                        continue
                    applied_correction = record[1]
                    if self.config['extend_saved_map']:
                        anchor_id = record[4]
                        anchor = compose(self.saved_reference[3], Pose(*record[5]))
                        self.completion.register_anchor(anchor_id, (anchor.x, anchor.y, anchor.yaw))
                if applied_correction is not None:
                    sensor = self.snapshot_transform(msg.header.frame_id, when, applied_correction)
                    root = self.snapshot_transform('base_footprint', when, applied_correction)
                    correction = TransformStamped()
                    x, y, z, a = applied_correction
                    correction.transform.translation.x, correction.transform.translation.y = x, y
                    correction.transform.translation.z = z
                    correction.transform.rotation.z = math.sin(a/2)
                    correction.transform.rotation.w = math.cos(a/2)
                else:
                    sensor = self.tf_buffer.lookup_transform('map', msg.header.frame_id, when)
                    root = self.tf_buffer.lookup_transform('map', 'base_footprint', when)
                    correction = self.tf_buffer.lookup_transform('map', 'odom', when)
                chosen = msg, stamp, sensor, root, correction, anchor_id, applied_correction
                break
            except Exception:
                continue
        if chosen is None:
            self.reject('cloud_or_timestamped_tf_unavailable')
            return
        msg, stamp, sensor, root, correction, anchor_id, applied_correction = chosen
        try:
            ct, cq = correction.transform.translation, correction.transform.rotation
            correction_pose = np.array([ct.x, ct.y, ct.z,
                math.atan2(2*(cq.w*cq.z+cq.x*cq.y), 1-2*(cq.y*cq.y+cq.z*cq.z))])
            self.last_correction = correction_pose
            t = sensor.transform.translation
            origin = np.array([t.x, t.y, t.z])
            plane, model_details = None, {}
            if self.config['use_shared_ground']:
                model = self.ground.get(stamp, now)
                if model is None:
                    self.reject('waiting_for_shared_ground')
                    return
                plane, model_stamp, frame, model_id = model
                if frame != 'map':
                    when = rclpy.time.Time.from_msg(msg.header.stamp)
                    tf = (self.snapshot_transform(frame, when, applied_correction) if applied_correction is not None
                          else self.tf_buffer.lookup_transform('map', frame, when)).transform
                    plane = transform_plane(plane, rotation(tf.rotation),
                        [tf.translation.x, tf.translation.y, tf.translation.z])
                model_details = {'ground_model_id': model_id, 'ground_model_stamp': model_stamp}
            sensor_height = origin[2]-(height_at(plane, origin[:2]) if plane is not None else self.config['ground_z'])
            if not self.config['min_sensor_height'] <= sensor_height <= self.config['max_sensor_height']:
                self.reject('sensor_height_inconsistent_with_ground')
                return
            points = points_array(msg)@rotation(sensor.transform.rotation).T+origin
            rt = root.transform.translation
            # The robot's own torso and limbs must not become map obstacles.
            points = points[np.linalg.norm(points[:, :2]-[rt.x, rt.y], axis=1) > 0.45]
            began = time.monotonic()
            result = self.completion.integrate(points, origin, stamp, ground_plane=plane,
                                               map_from_odom=correction_pose, anchor_id=anchor_id)
            self.last_processed_ns = cloud_stamp_ns(msg)
            # A newer scan may already be queued but still waiting for its
            # timestamped TF. Preserve it for the next timer instead of
            # discarding it whenever an older ready scan has been processed.
            while self.pending:
                if cloud_stamp_ns(self.pending[0]) > self.last_processed_ns:
                    break
                self.pending.popleft()
            self.last_observation = {**result, 'stamp': stamp,
                                     **model_details,
                                     'sensor_height_above_ground_m': float(sensor_height),
                                     'integration_wall_sec': time.monotonic()-began,
                                     'update_wall_sec': time.monotonic()-update_began,
                                     'cloud_age_at_start_sec': now-stamp,
                                     'queued_newer_scans': len(self.pending)}
            self.reason = 'updating' if result['accepted'] else result['reason']
            if result['accepted']:
                self.publish_map()
                self.last_successful_observation_stamp = stamp
                self.last_successful_snapshot = self.snapshot_identity()
                self.last_successful_update_stamp = self.get_clock().now().nanoseconds*1e-9
                self.last_successful_update_monotonic = time.monotonic()
                self.publish_status()
        except MemoryError as exc:
            self.reject('map_capacity_exceeded')
            self.get_logger().error(str(exc))
        except Exception as exc:
            self.reject('invalid_cloud')
            self.get_logger().error(str(exc))

    def snapshot_transform(self, frame, when, correction=None):
        """Project exact-time local TF using an actually applied map alignment."""
        tf = deepcopy(self.tf_buffer.lookup_transform('odom', frame, when))
        t, q = tf.transform.translation, tf.transform.rotation
        x, y, z, a = self.slam_snapshot.correction if correction is None else correction
        c, s = math.cos(a), math.sin(a)
        t.x, t.y, t.z = c*t.x-s*t.y+x, s*t.x+c*t.y+y, t.z+z
        c, s = math.cos(a/2), math.sin(a/2)
        q.x, q.y, q.z, q.w = c*q.x-s*q.y, s*q.x+c*q.y, c*q.z+s*q.w, c*q.w-s*q.z
        tf.header.frame_id = 'map'
        return tf

    def publish_map(self):
        self.snapshot_statistics()
        grid = self.completion.data
        self.completed_snapshot = (grid, self.completion.resolution, self.completion.origin,
                                   self.seed_hash, self.completed_statistics)
        msg = OccupancyGrid()
        msg.header.frame_id = self.seed.header.frame_id
        now = self.get_clock().now()
        msg.header.stamp = now.to_msg()
        msg.info = deepcopy(self.seed.info)
        if self.map_token is not None:
            msg.info.map_load_time.sec, msg.info.map_load_time.nanosec = divmod(self.map_token, 10**9)
        msg.info.height, msg.info.width = self.completion.data.shape
        msg.info.resolution = self.completion.resolution
        x, y, yaw = self.completion.origin
        msg.info.origin.position.x, msg.info.origin.position.y = x, y
        msg.info.origin.orientation.z, msg.info.origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        if grid is self.published_grid:
            old = self.last_map_message
            elapsed_ns = now.nanoseconds - (old.header.stamp.sec*10**9 + old.header.stamp.nanosec)
            # Changed geometry and optimization tokens must reach Nav2 immediately.
            # Steady pixels need an occasional refresh only. Each newly fused observation
            # still updates source-time diagnostics and the save snapshot.
            if old.header.frame_id == msg.header.frame_id and old.info == msg.info and 0 <= elapsed_ns < 2_000_000_000:
                return
            msg.data = old.data
        else:
            packed = array('b')
            packed.frombytes(memoryview(grid).cast('B'))
            msg.data = packed
        self.publisher.publish(msg)
        self.last_map_message = msg
        self.published_grid = grid
        self.published_map_token = self.map_token

    def publish_display(self):
        self.display_map.update(self.last_map_message)

    def publish_status(self):
        now_ns = self.get_clock().now().nanoseconds
        now = now_ns * 1e-9
        local_usable, alignment_usable = self.observation_eligibility(now_ns, time.monotonic(), live=True)
        source_age = (None if self.last_successful_observation_stamp is None else
                      now-self.last_successful_observation_stamp)
        observation_usable = bool(local_usable and alignment_usable and
            self.latched_error is None and source_age is not None and
            -.05 <= source_age <= self.config['map_observation_timeout'] and
            self.last_successful_snapshot == self.snapshot_identity())
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        s = DiagnosticStatus()
        s.name = 'pm01/online_navigation_map'
        s.hardware_id = 'localized_lidar'
        s.level = bytes([0 if self.reason in ('updating', 'updates_disabled') else 1])
        s.message = self.reason
        values = {'seed_topic': self.config['seed_topic'],
                  'inbox_overflows': self.inbox_overflows,
                  'fresh_map': self.config['fresh_map'],
                  'localization_mode': self.config['prior_alignment_mode'],
                  'manual_alignment_revision': self.manual_revision,
                  'published_map_token': self.published_map_token, 'session_id': self.config['session_id'],
                  'slam_map_revision': None if self.slam_snapshot is None else self.slam_snapshot.revision,
                  'map_revision': None if self.slam_snapshot is None else self.slam_snapshot.revision,
                  'map_epoch': None if self.slam_snapshot is None else self.slam_snapshot.epoch,
                  'map_optimization_revision': (None if self.slam_snapshot is None else
                                                self.slam_snapshot.optimization_revision),
                  'alignment_epoch': self.alignment_epoch,
                  'alignment_optimization_revision': self.alignment_optimization_revision,
                  'handover_map_usable': bool(local_usable and self.latched_error is None and
                      self.completed_snapshot is not None and source_age is not None and
                      -.05 <= source_age <= self.config['map_observation_timeout'] and
                      self.reason in ('updating', 'waiting_for_graph_anchors', 'map_alignment_unhealthy_or_stale')),
                  'local_observation_usable': local_usable,
                  'alignment_usable': alignment_usable,
                  'map_alignment_usable': alignment_usable,
                  'observation_usable': observation_usable,
                  'source_stamp': self.last_successful_observation_stamp,
                  'source_age_sec': source_age,
                  'output_topic': self.config['output_topic'],
                  'ground_truth_used': False, 'mode': 'continuous_hit_miss_with_height_memory',
                  'ground_source': 'shared_automatic' if self.config['use_shared_ground'] else 'manual_reference',
                  'configured_ground_z': None if self.config['use_shared_ground'] else self.config['ground_z'],
                  'ray_clearance_m': self.config['ray_clearance'],
                  'localization_correction_resets': self.correction_resets,
                  'lio_reference_resets': self.correction_resets,
                  'localization_support': self.health_modes,
                  'last_successful_update_stamp': self.last_successful_update_stamp,
                  'last_successful_update_age_sec': (
                      None if self.last_successful_update_monotonic is None else
                      time.monotonic()-self.last_successful_update_monotonic),
                  'observation_age_sec': (self.get_clock().now().nanoseconds*1e-9-
                      self.last_observation['stamp'] if 'stamp' in self.last_observation else None),
                  'last_observation': self.last_observation, 'rejected_updates': self.rejected,
                  'health_checks': {topic: {
                      'valid': h[2], 'receive_age_sec': time.monotonic()-h[0],
                      'stamp_age_sec': (self.get_clock().now().nanoseconds - h[1]) * 1e-9}
                      for topic, h in tuple(self.received_health.items())}}
        values.update(self.completed_statistics)
        values.update(self.completed_geometry)
        values.update(self.loop_timing)
        s.values = [KeyValue(key=k, value=json.dumps(v)) for k, v in values.items()]
        msg.status = [s]
        self.status_publisher.publish(msg)

    def save(self, request, response):
        del request
        snapshot = self.completed_snapshot
        if snapshot is None:
            response.success, response.message = False, 'No seed map received'
            return response
        data, resolution, origin, seed_hash, statistics = snapshot
        if not np.any(data >= 0):
            response.success, response.message = False, 'Map contains only unknown cells; wait for a valid update'
            return response
        try:
            directory = Path(self.config['save_root']).expanduser()/datetime.datetime.now(
                datetime.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
            directory.mkdir(parents=True, exist_ok=False)
            image = np.full(data.shape, 205, np.uint8)
            image[(data >= 0) & (data < 65)] = 254
            image[data >= 65] = 0
            height, width = image.shape
            (directory/'map.pgm').write_bytes(
                f'P5\n{width} {height}\n255\n'.encode()+np.flipud(image).tobytes())
            metadata = {'image': 'map.pgm', 'resolution': resolution,
                        'origin': list(origin), 'negate': 0,
                        'occupied_thresh': 0.65, 'free_thresh': 0.196, 'mode': 'trinary'}
            (directory/'map.yaml').write_text(json.dumps(metadata, indent=2)+'\n')
            (directory/'completion.json').write_text(json.dumps({
                'seed_data_sha256': seed_hash, 'config': self.config,
                **statistics, 'ground_truth_used': False}, indent=2)+'\n')
            response.success, response.message = True, str(directory/'map.yaml')
        except Exception as exc:
            response.success, response.message = False, str(exc)
        return response


def main():
    rclpy.init()
    node = OnlineNavigationMap()
    try:
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
