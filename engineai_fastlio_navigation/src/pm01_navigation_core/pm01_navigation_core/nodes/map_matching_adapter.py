#!/usr/bin/env python3
"""Adapt matched SLAM poses to map/odom and report matching observations.

The SLAM path applies validated matches using odometry from the measurement
time. Observations between graph keyframes retain the last committed anchor.
In saved mode only a scan-verified AMCL alignment is broadcast.
"""
import json
import math
import time
import uuid

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener, TransformException
from visualization_msgs.msg import Marker

from pm01_navigation_core.localization.map_alignment import Pose, compose, map_to_odom, yaw_from_quaternion
from pm01_navigation_core.localization.slam_updates import SlamUpdate, SnapshotInbox
from pm01_navigation_core.localization.map_localization_health import MotionSinceMatch


class MapMatchingAdapter(Node):
    def __init__(self):
        super().__init__('map_matching_adapter')
        defaults = dict(backend='slam', session_id='', map_commit_mode='standalone', max_data_age=1., max_position_std=.65,
                        max_yaw_std=.5, max_unmatched_travel=1., max_unmatched_turn=.7,
                        motion_resolution_m=.02, motion_resolution_rad=.01,
                        saved_search_radius_m=.5, saved_search_yaw_rad=math.pi/4)
        self.declare_parameters('', list(defaults.items()))
        self.config = {k: self.get_parameter(k).value for k in defaults}
        if self.config['backend'] not in ('slam', 'amcl') or any(
                not math.isfinite(self.config[k]) or self.config[k] <= 0
                for k in defaults if k not in ('backend', 'session_id', 'map_commit_mode')):
            raise ValueError('Invalid matching diagnostic configuration')
        if (self.config['motion_resolution_m'] >= self.config['max_unmatched_travel'] or
                self.config['motion_resolution_rad'] >= self.config['max_unmatched_turn']):
            raise ValueError('Motion resolutions must be below unmatched-motion limits')
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self) if self.config['backend'] == 'slam' else None
        self.pending_poses = {}
        self.applied_stamp_ns = -1
        self.match_updates = {}
        self.backend_state = 'waiting_for_validated_backend'
        self.backend_stamp = -1
        self.last_rejection_ns = -1
        self.latest_backend_accepted = False
        self.backend_epoch = None
        self.retired_epochs = set()
        self.map_snapshots = SnapshotInbox()
        self.map_optimization_revision = 0
        self.required_optimization_revision = 0
        self.awaiting_map_revision = False
        self.correction = None
        self.correction_stamp = None
        self.applied_map_from_odom = None
        self.anchor_id = None
        self.anchor_pose = None
        self.epoch, self.revision = uuid.uuid4().hex, 0
        self.optimization_revision = 0
        self.scan_stamp = self.scan_received = self.pose_received = None
        self.odom = self.odom_at_match = None
        self.odom_stamp_ns = self.heading_stamp_ns = None
        self.unmatched_motion = MotionSinceMatch(self.config['motion_resolution_m'],
                                                self.config['motion_resolution_rad'])
        self.unmatched_path = self.unmatched_rotation = 0.
        self.covariance = None
        self.prepared_map = None
        self.prepared_resolution = self.active_resolution = 0.
        self.costmap_token = -1
        self.active_token = -1
        self.transition_started = None
        self.proposed_correction = None
        self.proposed_revision = -1
        self.tf_wait = None
        self.tf_wait_stamp = -1
        self.broadcast_stamp_ns = -1
        self.first_received = {}
        self.match_apply_ms = None
        self.retry_guard = self.create_guard_condition(self.retry_pair)
        self.map_received = False
        self.pub = self.create_publisher(DiagnosticArray, '/pm01/localization_status', 10)
        self.heading_pub = self.create_publisher(Marker, '/pm01/current_heading', 1)
        self.saved = None
        self.extension = self.declare_parameter('extend_saved_map', False).value
        if self.config['backend'] == 'amcl' and self.config['map_commit_mode'] == 'saved':
            from pm01_navigation_core.nodes.saved_localization import SavedLocalization
            if self.config['saved_search_radius_m'] > 4. or self.config['saved_search_yaw_rad'] > math.pi/2:
                raise ValueError('Saved-map search must be local to the initial pose')
            if self.extension:
                from pm01_navigation_core.nodes.continuing_saved_localization import ContinuingSavedLocalization
                self.saved = ContinuingSavedLocalization(self)
            else:
                self.saved = SavedLocalization(self)
            self.saved_broadcaster = TransformBroadcaster(self)
            self.saved_tf_scan_ns = -1
        pose_topic = '/amcl_pose' if self.config['backend'] == 'amcl' else '/pm01/slam_pose'
        self.create_subscription(PoseWithCovarianceStamped, pose_topic, self.on_pose, 10)
        if self.broadcaster is not None:
            self.create_subscription(String, '/pm01/slam_match_update', self.on_match_update, 100)
            self.create_subscription(DiagnosticArray, '/pm01/prepared_map', self.on_prepared,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(Header, '/pm01/global_map_applied', self.on_applied,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(String, '/pm01/slam_map_revision', self.on_map_revision,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.2, self.heartbeat)

    def heartbeat(self):
        if self.saved:
            self.saved.observe()
        self.tick(retry_pairs=self.tf_wait_stamp in self.pending_poses)

    def on_scan(self, msg):
        self.scan_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.scan_received = time.monotonic()
        if self.saved:
            before = self.saved.reason
            self.saved.scan = msg
            if self.extension:
                self.saved.receive_scan(msg)
            self.saved.observe()
            if self.saved.reason != before:
                self.tick()

    def broadcast_saved_fix(self):
        saved = self.saved
        if saved.phase != 'track' or saved.valid_from is None or saved.scan_ns <= self.saved_tf_scan_ns:
            return
        pose = saved.verified
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = pose.x, pose.y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(pose.yaw/2), math.cos(pose.yaw/2)
        # Supply measurement-time and near-future consumers. Timestamp both
        # from this verified scan, so heartbeats cannot extend a stale fix.
        for ns in (saved.scan_ns, saved.scan_ns+300_000_000):
            tf.header.stamp = rclpy.time.Time(nanoseconds=ns).to_msg()
            self.saved_broadcaster.sendTransform(tf)
        self.saved_tf_scan_ns = saved.scan_ns
        self.broadcast_stamp_ns = ns

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        current = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        if not all(math.isfinite(v) for v in current):
            return
        if self.saved:
            stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            stamps = self.saved.odom_stamps
            if not stamps or stamp > stamps[-1]:
                stamps.append(stamp)
        if self.odom_at_match is not None:
            if self.unmatched_motion.position is None:
                self.unmatched_motion.reset(self.odom_at_match)
            self.unmatched_path, self.unmatched_rotation = self.unmatched_motion.update(current)
        self.odom = current
        self.odom_stamp_ns = (rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
                              if msg.header.frame_id == 'odom' else None)

    def publish_heading(self, usable, now_ns):
        """Show a measured pose in map coordinates without a second TF lookup in RViz."""
        if not self.heading_pub.get_subscription_count():
            return
        if self.saved:
            correction, odom, stamp = self.saved.verified, self.saved.verified_odom, self.saved.scan_ns
        else:
            correction = self.correction
            odom = Pose(*self.odom) if self.odom is not None else None
            stamp = self.odom_stamp_ns
        max_age = round(self.config['max_data_age'] * 1e9)
        current = (usable and correction is not None and odom is not None and stamp is not None
                   and 0 <= now_ns - stamp < max_age)
        if self.heading_stamp_ns is None and not current:
            return
        if current and self.heading_stamp_ns is not None and stamp <= self.heading_stamp_ns:
            return
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'current_heading'
        if not current:
            marker.action = Marker.DELETE
            self.heading_pub.publish(marker)
            self.heading_stamp_ns = None
            return
        pose = compose(correction, odom)
        marker.header.stamp = rclpy.time.Time(nanoseconds=stamp).to_msg()
        marker.type, marker.action = Marker.ARROW, Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = pose.x, pose.y, .05
        marker.pose.orientation.z = math.sin(pose.yaw / 2)
        marker.pose.orientation.w = math.cos(pose.yaw / 2)
        marker.scale.x, marker.scale.y, marker.scale.z = .60, .09, .09
        marker.color.g, marker.color.b, marker.color.a = .59, .86, 1.
        marker.lifetime = Duration(nanoseconds=stamp + max_age - now_ns).to_msg()
        self.heading_pub.publish(marker)
        self.heading_stamp_ns = stamp

    def on_pose(self, msg):
        if msg.header.frame_id != 'map': return
        if self.broadcaster is not None:
            stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            if stamp > self.applied_stamp_ns:
                self.pending_poses[stamp] = msg
                self.first_received.setdefault(stamp, time.monotonic())
                if len(self.pending_poses) > 10:
                    oldest = min(self.pending_poses)
                    del self.pending_poses[oldest]
                    self.first_received.pop(oldest, None)
                if stamp in self.match_updates:
                    self.tick()
        else:
            if self.saved and not self.saved.amcl_pose(msg):
                return
            self.pose_received = time.monotonic()
            self.covariance = [msg.pose.covariance[k] for k in (0, 7, 35)]
            self.odom_at_match = self.odom
            self.unmatched_motion.reset(self.odom_at_match)
            self.unmatched_path = self.unmatched_rotation = 0.

    def on_match_update(self, msg):
        try:
            update = SlamUpdate.parse(msg.data)
        except (ValueError, TypeError, KeyError):
            self.backend_state = 'invalid_backend_metadata'
            self.latest_backend_accepted = False
            self.proposed_correction = None
            self.tick()
            return
        if update.accepted and update.anchor_id < 0:
            self.backend_state = 'invalid_backend_metadata'
            self.latest_backend_accepted = False
            self.proposed_correction = None
            self.tick()
            return
        if update.epoch in self.retired_epochs:
            return
        if self.backend_epoch is not None and update.epoch != self.backend_epoch:
            self.retired_epochs.add(self.backend_epoch)
            self.retired_epochs.add(update.epoch)
            self.backend_state = 'backend_restarted_restart_session'
            self.latest_backend_accepted = False
            self.pending_poses.clear()
            self.match_updates.clear()
            self.tick()
            return
        self.backend_epoch = update.epoch
        if update.stamp_ns > self.backend_stamp:
            self.backend_stamp = update.stamp_ns
            self.latest_backend_accepted = update.accepted
            self.observe_revision(update)
            if not update.accepted:
                self.proposed_correction = None
                self.last_rejection_ns = update.stamp_ns
                self.backend_state = update.reason
            elif self.backend_state != 'tracking':
                # Acceptance metadata can arrive before its pose or exact-time
                # odometry. Recovery is not complete until that pose is applied.
                # An already healthy ordinary stream keeps its held alignment.
                self.backend_state = 'waiting_for_accepted_pose'
        # The backend event already carries both measured poses. Check the independent
        # stamped odometry before issuing a continuation decision while the ROS pose is in flight.
        if update.accepted and self.transition_started is not None and update.stamp_ns == self.backend_stamp:
            self.proposed_correction = None
            try:
                measured = self.exact_odometry(update, rclpy.time.Time(nanoseconds=update.stamp_ns))
                if measured is not None:
                    self.proposed_correction = map_to_odom(Pose(*update.pose), measured)
                    self.proposed_revision = update.optimization_revision
            except (ValueError, LookupError, TransformException):
                pass
        if update.accepted:
            self.match_updates[update.stamp_ns] = update
            while len(self.match_updates) > 128:
                self.match_updates.pop(min(self.match_updates))
        if update.stamp_ns in self.pending_poses or not update.accepted or update.event == 'loop_closure':
            self.tick()

    def on_map(self, msg):
        self.map_received = bool(msg.info.width and msg.info.height and any(v >= 0 for v in msg.data))
        if self.saved and self.map_received:
            try:
                if msg.header.frame_id != 'map':
                    raise ValueError('Expected saved map in map frame')
                self.saved.load(msg)
            except (ValueError, TypeError, OverflowError):
                self.saved.phase, self.saved.reason = 'invalid', 'invalid_saved_map'
                self.saved.valid_from = None
        if self.broadcaster is not None and self.map_received:
            try:
                self.adopt_map_revision(self.map_snapshots.map(
                    msg.header.stamp.sec*10**9+msg.header.stamp.nanosec, True))
            except ValueError:
                self.backend_state = 'backend_restarted_restart_session'

    def observe_revision(self, update):
        if update.epoch != self.backend_epoch:
            return
        self.required_optimization_revision = max(self.required_optimization_revision,
                                                  update.optimization_revision)
        if update.optimization_revision > self.optimization_revision and self.correction is not None:
            now = time.monotonic()
            since = min(now, update.optimization_started) if update.optimization_started > 0 else now
            self.transition_started = min(since, self.transition_started or since)

    def on_map_revision(self, msg):
        try:
            update = SlamUpdate.parse(msg.data)
            before = self.transition_started
            self.observe_revision(update)
            pair = self.map_snapshots.update(update)
            self.adopt_map_revision(pair)
            if pair is None and self.transition_started != before:
                self.tick()
        except (ValueError, KeyError, TypeError):
            self.backend_state = 'invalid_map_revision'

    def adopt_map_revision(self, pair):
        if pair is not None:
            self.map_optimization_revision = pair[1].optimization_revision
            self.tick()

    def on_prepared(self, msg):
        if len(msg.status) != 1:
            return
        try:
            values = {p.key: p.value for p in msg.status[0].values}
            if (values['session_id'] != self.config['session_id'] or
                    (self.backend_epoch is not None and values['epoch'] != self.backend_epoch)):
                return
            candidate = (values['epoch'], int(values['optimization_revision']), int(values['token']))
            resolution = float(values['resolution'])
            if (not math.isfinite(resolution) or resolution <= 0 or candidate[2] < 0 or
                    (self.prepared_map and self.prepared_map[0] == candidate[0] and
                     candidate[1] < self.prepared_map[1])):
                return
        except (KeyError, ValueError, TypeError):
            return
        self.prepared_map, self.prepared_resolution = candidate, resolution
        self.tick()

    def on_applied(self, msg):
        if msg.frame_id == self.config['session_id']:
            self.costmap_token = msg.stamp.sec*10**9 + msg.stamp.nanosec
            self.tick()

    def retry_pair(self):
        if self.pending_poses and self.latest_backend_accepted:
            self.tick()

    def wait_for_odometry(self, stamp):
        if self.tf_wait is not None and not self.tf_wait.done():
            if self.tf_wait_stamp >= stamp.nanoseconds:
                return
            self.tf_wait.cancel()
        self.tf_wait_stamp = stamp.nanoseconds
        future = self.tf.wait_for_transform_async('odom', 'navigation_base', stamp)
        self.tf_wait = future
        future.add_done_callback(lambda _: self.retry_guard.trigger() if self.context.ok() else None)

    def exact_odometry(self, update, when):
        if not self.tf.can_transform('odom', 'navigation_base', when):
            return None
        tf = self.tf.lookup_transform('odom', 'navigation_base', when).transform
        t, r = tf.translation, tf.rotation
        pose = Pose(t.x, t.y, yaw_from_quaternion(r.x, r.y, r.z, r.w))
        if (not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw)) or
                math.hypot(pose.x-update.odom[0], pose.y-update.odom[1]) > 1e-4 or
                abs(math.remainder(pose.yaw-update.odom[2], 2*math.pi)) > 1e-4):
            raise ValueError('Backend and adapter odometry disagree')
        return pose

    def map_is_prepared(self, update):
        mode = self.config['map_commit_mode']
        if mode == 'standalone':
            return update.optimization_revision == self.map_optimization_revision
        return bool(self.prepared_map and
                    self.prepared_map[:2] == (update.epoch, update.optimization_revision) and
                    (mode == 'mapping' or self.correction is None or self.prepared_map[2] == self.costmap_token))

    def tick(self, retry_pairs=True):
        c = self.config; wall = time.monotonic()
        now_ns = self.get_clock().now().nanoseconds
        now = now_ns*1e-9
        self.awaiting_map_revision = self.required_optimization_revision > self.optimization_revision
        # Use the newest complete pair with exact-time TF. A newer pose may
        # arrive one callback before its metadata or its odometry transform.
        for stamp in (sorted(self.pending_poses, reverse=True) if retry_pairs else ()):
            if not self.latest_backend_accepted or stamp <= self.last_rejection_ns:
                break
            update = self.match_updates.get(stamp)
            if (update is None or update.optimization_revision != self.required_optimization_revision or
                    self.map_snapshots.epoch not in (None, update.epoch)):
                continue
            msg = self.pending_poses[stamp]
            try:
                when = rclpy.time.Time.from_msg(msg.header.stamp)
                odom_pose = self.exact_odometry(update, when)
                if odom_pose is None:
                    self.wait_for_odometry(when)
                    continue
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                pose_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
                if (not all(math.isfinite(v) for v in (p.x, p.y, pose_yaw)) or
                        math.hypot(p.x-update.pose[0], p.y-update.pose[1]) > 1e-6 or
                        abs(math.atan2(math.sin(pose_yaw-update.pose[2]),
                                       math.cos(pose_yaw-update.pose[2]))) > 1e-6):
                    raise ValueError('Pose and backend revision disagree')
                if not all(math.isfinite(v) and v >= -1e-9 for v in
                           [msg.pose.covariance[k] for k in (0, 7, 35)]):
                    raise ValueError('Invalid covariance')
                correction = map_to_odom(Pose(p.x, p.y, pose_yaw), odom_pose)
                # Publish one applied alignment tuple only after metadata,
                # stamped pose, optimized map and exact odometry agree. A
                # candidate arrival must not relabel old evidence with a new
                # graph anchor before its transform is actually in effect.
                self.proposed_correction = correction
                self.proposed_revision = update.optimization_revision
                if not self.map_is_prepared(update):
                    break
                if self.prepared_map:
                    self.active_token = self.prepared_map[2]
                    self.active_resolution = self.prepared_resolution
                self.correction = correction
                self.awaiting_map_revision = False
                self.transition_started = None
                self.match_apply_ms = 1000 * (time.monotonic() - self.first_received.get(stamp, wall))
                self.first_received = {t: w for t, w in self.first_received.items() if t > stamp}
                self.epoch, self.revision = update.epoch, update.revision
                self.optimization_revision = update.optimization_revision
                self.applied_map_from_odom = [correction.x, correction.y, correction.z, correction.yaw]
                self.anchor_id = update.anchor_id
                self.anchor_pose = list(update.anchor_pose)
                self.pose_received = time.monotonic()
                self.covariance = [msg.pose.covariance[k] for k in (0, 7, 35)]
                self.odom_at_match = odom_pose.x, odom_pose.y, odom_pose.yaw
                self.unmatched_motion.reset(self.odom_at_match)
                if self.odom is not None:
                    self.unmatched_path, self.unmatched_rotation = self.unmatched_motion.update(self.odom)
                else:
                    self.unmatched_path = self.unmatched_rotation = 0.
                self.correction_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
                self.applied_stamp_ns = stamp
                self.pending_poses = {t: p for t, p in self.pending_poses.items() if t > stamp}
                self.backend_state = 'tracking'
                break
            except Exception:
                if stamp == self.backend_stamp:
                    self.proposed_correction = None
                continue
        if self.broadcaster is not None and self.correction is not None:
            tf = TransformStamped(); tf.header.frame_id = 'map'; tf.child_frame_id = 'odom'
            # A constant alignment is valid between matches. The source
            # measurement time remains separately reported below.
            tf.header.stamp = (self.get_clock().now()+Duration(seconds=.3)).to_msg()
            tf.transform.translation.x, tf.transform.translation.y = self.correction.x, self.correction.y
            tf.transform.rotation.z = math.sin(self.correction.yaw/2)
            tf.transform.rotation.w = math.cos(self.correction.yaw/2)
            self.broadcaster.sendTransform(tf)
            self.broadcast_stamp_ns = tf.header.stamp.sec*10**9 + tf.header.stamp.nanosec
        reason, tf_age = 'tracking', None
        saved_reason = self.saved.status(now_ns) if self.saved else 'tracking'
        if self.saved and saved_reason == 'tracking':
            self.broadcast_saved_fix()
        if self.awaiting_map_revision:
            reason = 'waiting_for_optimized_map'
        elif self.broadcaster is not None and self.optimization_revision < self.map_optimization_revision:
            reason = 'waiting_for_accepted_pose'
        elif self.broadcaster is not None and self.backend_state != 'tracking':
            reason = self.backend_state
        elif (c['map_commit_mode'] == 'fresh' and self.active_token >= 0 and
              self.costmap_token != self.active_token):
            reason = 'waiting_for_global_costmap'
        elif not self.map_received:
            reason = 'waiting_for_map'
        elif saved_reason != 'tracking':
            reason = saved_reason
        elif self.extension and self.saved.await_costmap:
            reason = 'waiting_for_global_costmap'
        elif self.pose_received is None:
            reason = 'waiting_for_first_map_match'
        elif self.scan_received is None or wall-self.scan_received > c['max_data_age'] or not (
                -.05 <= now-self.scan_stamp <= c['max_data_age']):
            reason = 'scan_stale'
        elif (not all(math.isfinite(v) and v >= -1e-9 for v in self.covariance) or
              (c['backend'] == 'amcl' and not (self.extension and self.saved.applied is not None) and
                                        (max(self.covariance[:2]) > c['max_position_std']**2 or
                                         self.covariance[2] > c['max_yaw_std']**2))):
            reason = 'map_match_uncertain'
        elif self.odom is not None and self.odom_at_match is not None:
            a, b = self.odom, self.odom_at_match
            turn = abs(math.atan2(math.sin(a[2]-b[2]), math.cos(a[2]-b[2])))
            if math.hypot(a[0]-b[0], a[1]-b[1]) > c['max_unmatched_travel'] or turn > c['max_unmatched_turn']:
                reason = 'map_match_not_advancing'
        try:
            tf = self.tf.lookup_transform('map', 'odom', rclpy.time.Time())
            tf_age = now-(tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9)
            # AMCL intentionally dates its correction slightly into the future.
            if reason == 'tracking' and not -.6 <= tf_age <= c['max_data_age']:
                reason = 'map_transform_stale'
        except Exception:
            if reason == 'tracking': reason = 'waiting_for_map_transform'
        travel = turn = None
        if self.odom is not None and self.odom_at_match is not None:
            travel, turn = self.unmatched_path, self.unmatched_rotation
            if reason == 'tracking' and (travel > c['max_unmatched_travel'] or turn > c['max_unmatched_turn']):
                reason = 'map_match_not_advancing'
        temporary_rejection = self.backend_state in (
            'recovering', 'yaw_residual', 'translation_residual', 'weak_response',
            'insufficient_support', 'ambiguous_peak', 'cumulative_yaw_residual',
            'waiting_for_accepted_pose')
        held_alignment_usable = bool(self.correction is not None and temporary_rejection and
            not self.awaiting_map_revision and self.optimization_revision == self.map_optimization_revision and
            travel is not None and
            travel <= c['max_unmatched_travel'] and turn <= c['max_unmatched_turn'] and
            tf_age is not None and -.6 <= tf_age <= c['max_data_age'] and
            self.scan_received is not None and wall-self.scan_received <= c['max_data_age'] and
            -.05 <= now-self.scan_stamp <= c['max_data_age'])
        self.publish_heading(reason == 'tracking' or held_alignment_usable, now_ns)
        msg = DiagnosticArray(); msg.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus(name='pm01/map_matching', message=reason,
                                  level=bytes([0 if reason == 'tracking' else 1]))
        values = dict(mode=c['backend'], matched=reason == 'tracking', epoch=self.epoch,
                      revision=self.revision, map_to_odom_age_sec=tf_age,
                      optimization_revision=self.optimization_revision,
                      map_optimization_revision=self.map_optimization_revision,
                      awaiting_map_revision=self.awaiting_map_revision,
                      correction_source_stamp=self.correction_stamp, correction_source_ns=self.applied_stamp_ns,
                      map_from_odom=self.applied_map_from_odom,
                      anchor_id=self.anchor_id, anchor_pose=self.anchor_pose,
                      scan_receive_age_sec=None if self.scan_received is None else wall-self.scan_received,
                      pose_receive_age_sec=None if self.pose_received is None else wall-self.pose_received,
                      covariance_xy_yaw=self.covariance, motion_output_controlled=False)
        values.update(held_alignment_usable=held_alignment_usable,
                      unmatched_travel_m=travel, unmatched_turn_rad=turn)
        # Compare at the robot and its lookahead, where the change matters for the footprint.
        offset = None
        if (self.transition_started is not None and self.odom and self.correction and self.proposed_correction
                and self.latest_backend_accepted and self.proposed_revision == self.required_optimization_revision):
            x, y, yaw = self.odom
            offsets = []
            for d in (0., .6):
                px, py = x+d*math.cos(yaw), y+d*math.sin(yaw)
                def project(c):
                    return (c.x+math.cos(c.yaw)*px-math.sin(c.yaw)*py,
                            c.y+math.sin(c.yaw)*px+math.cos(c.yaw)*py)
                offsets.append(math.dist(project(self.correction), project(self.proposed_correction)))
            offset = max(offsets)
        grid_resolution = min(self.prepared_resolution, self.active_resolution)
        transition_safe = bool(offset is not None and 0 < grid_resolution and
            offset <= grid_resolution and self.active_token >= 0 and
            self.scan_received is not None and wall-self.scan_received <= c['max_data_age'] and
            tf_age is not None and -.6 <= tf_age <= c['max_data_age'] and
            travel is not None and travel <= c['max_unmatched_travel'] and turn <= c['max_unmatched_turn'])
        change = self.proposed_correction if self.transition_started is not None and transition_safe else None
        values.update(alignment_tf_ns=self.broadcast_stamp_ns, map_resolution=grid_resolution,
                      pending_alignment_x=change.x if change else None,
                      pending_alignment_y=change.y if change else None,
                      pending_alignment_yaw=change.yaw if change else None,
                      active_alignment_x=self.correction.x if self.correction else None,
                      active_alignment_y=self.correction.y if self.correction else None,
                      active_alignment_yaw=self.correction.yaw if self.correction else None,
                      active_map_token=self.active_token, transition_safe=transition_safe,
                      transition_started=self.transition_started, pending_optimization=self.required_optimization_revision,
                      correction_offset_m=offset, match_apply_ms=self.match_apply_ms)
        values['backend_state'] = self.backend_state if self.broadcaster is not None else 'amcl'
        values['session_id'] = c['session_id']
        values['alignment_established'] = self.broadcaster is not None and self.correction is not None
        if self.saved:
            trusted = reason == 'tracking'
            correction = self.saved.verified
            if self.extension:
                values.update(self.saved.graph_fields())
                values['backend_state'] = ('saved_live_slam' if self.saved.reference is not None
                                           else 'saved_initial_localization')
            values.update(alignment_established=trusted, saved_pose_state=saved_reason,
                          saved_odometry_step=self.saved.last_jump,
                          saved_check=self.saved.check_reason, saved_search_stage=self.saved.phase,
                          saved_correction_m=self.saved.delta_m, saved_correction_rad=self.saved.delta_yaw,
                          saved_predicted_score=self.saved.predicted_score,
                          saved_map_generation=self.saved.generation, saved_scan_score=self.saved.score,
                          saved_valid_from_ns=self.saved.valid_from if trusted else None,
                          saved_scan_ns=self.saved.scan_ns if trusted else None,
                          saved_map_from_odom=([correction.x, correction.y, correction.z, correction.yaw]
                                               if trusted else None))
        status.values = [KeyValue(key=k, value=json.dumps(v)) for k, v in values.items()]
        msg.status = [status]; self.pub.publish(msg)


def main():
    rclpy.init(); node = MapMatchingAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.saved:
            node.saved.close()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
