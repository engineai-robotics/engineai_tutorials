"""Place a live SLAM graph in a saved map using independently verified observations."""
from collections import deque
import json
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header, String
from tf2_ros import TransformException

from pm01_navigation_core.localization.map_alignment import Pose, compose, map_to_odom, scan_endpoints, wrap
from pm01_navigation_core.localization.slam_updates import SlamUpdate
from pm01_navigation_core.nodes.saved_localization import SavedLocalization, close, planar


def planar_tuple(p):
    return p.x, p.y, p.yaw


class ContinuingSavedLocalization(SavedLocalization):
    def __init__(self, node):
        super().__init__(node)
        self.session = node.config['session_id']
        self.graph_epoch = None
        self.reference = self.proposal = self.applied = None
        self.graph_revision = self.sequence = 0
        self.last_input = self.last_used = -1
        self.updates, self.poses, self.scans, self.bootstrap_fixes = {}, {}, {}, {}
        self.revisit_job = None
        self.revisit_samples = deque(maxlen=3)
        self.next_revisit = 0
        self.revisit_count = 0
        self.map_token = self.costmap_token = None
        self.await_costmap = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.reference_pub = node.create_publisher(String, '/pm01/saved_graph_reference', qos)
        self.bootstrap_pub = node.create_publisher(LaserScan, '/pm01/saved_bootstrap_scan', qos_profile_sensor_data)
        node.create_subscription(String, '/pm01/saved_map_applied', self.on_applied, qos)
        node.create_subscription(Header, '/pm01/global_map_applied', self.on_costmap, qos)
        node.create_subscription(String, '/pm01/slam_match_update', self.on_update, 100)
        node.create_subscription(PoseWithCovarianceStamped, '/pm01/slam_pose', self.on_graph_pose, 10)

    @staticmethod
    def remember(buffer, ns, value):
        buffer[ns] = value
        while len(buffer) > 24:
            del buffer[min(buffer)]

    def initial_pose(self, msg):
        old = self.hint_id
        super().initial_pose(msg)
        if self.hint_id == old:
            return
        self.reference = self.proposal = self.applied = None
        self.bootstrap_fixes.clear()
        self.revisit_samples.clear()
        self.last_used = self.used_ns
        self.node.tick()

    def amcl_pose(self, msg):
        return self.reference is None and self.proposal is None and super().amcl_pose(msg)

    def receive_scan(self, scan):
        ns = Time.from_msg(scan.header.stamp).nanoseconds
        self.remember(self.scans, ns, scan)
        if self.reference is None and self.proposal is None and self.phase in ('search', 'confirm', 'track', 'recover'):
            self.bootstrap_pub.publish(scan)

    def observe(self):
        if self.phase in ('idle', 'invalid') or self.map is None:
            return
        if self.reference is None and self.proposal is None:
            super().observe()
            if self.phase == 'track' and self.valid_from is not None:
                self.remember(self.bootstrap_fixes, self.scan_ns, self.verified)
        self.advance()

    def on_graph_pose(self, msg):
        if msg.header.frame_id != 'pm01_session_map':
            return
        self.remember(self.poses, Time.from_msg(msg.header.stamp).nanoseconds, msg)
        self.advance()

    def on_update(self, msg):
        try:
            update = SlamUpdate.parse(msg.data)
        except (ValueError, KeyError, TypeError):
            return
        if self.graph_epoch is not None and self.graph_epoch != update.epoch:
            self.initial_epoch_lost()
        self.graph_epoch = update.epoch
        if update.stamp_ns <= self.last_input:
            return
        self.last_input = update.stamp_ns
        self.remember(self.updates, update.stamp_ns, update)
        if not update.accepted:
            self.revisit_samples.clear()
            if self.reference is not None and self.proposal is None:
                self.reason = 'saved_slam_' + update.reason
                self.valid_from = None
                self.node.tick()
            return
        self.advance()

    def initial_epoch_lost(self):
        self.reference = self.proposal = self.applied = None
        self.updates.clear()
        self.poses.clear()
        self.bootstrap_fixes.clear()
        self.revisit_samples.clear()
        self.valid_from = self.hint = self.verified = self.verified_odom = None
        self.hint_id += 1
        self.phase, self.reason = 'idle', 'saved_pose_needs_hint'
        self.last_used = self.last_input = -1
        self.node.tick()

    def propose(self, transform, optimization):
        self.sequence += 1
        self.proposal = (self.sequence, optimization, transform)
        self.revisit_samples.clear()
        self.valid_from = None
        self.phase, self.reason = 'handoff', 'updating_saved_map_revision'
        packet = dict(session=self.session, epoch=self.graph_epoch, sequence=self.sequence,
                      optimization=optimization, map_from_graph=planar_tuple(transform))
        self.reference_pub.publish(String(data=json.dumps(packet)))
        self.node.tick()

    def on_applied(self, msg):
        if self.proposal is None:
            return
        try:
            data = json.loads(msg.data)
            seq, revision, reference = self.proposal
            if (data['session'], data['epoch'], data['sequence'], data['optimization']) != (
                    self.session, self.graph_epoch, seq, revision):
                return
            token = data['token']
            if type(token) is not int or token <= 0:
                return
        except (ValueError, TypeError, KeyError):
            return
        self.proposal = None
        self.await_costmap = (self.await_costmap or
                              (self.map_token is not None and self.map_token == self.costmap_token))
        self.map_token = token
        self.await_costmap &= self.map_token != self.costmap_token
        self.reference, self.graph_revision, self.generation = reference, revision, seq
        self.phase, self.reason = 'handoff', 'waiting_for_live_slam_match'
        self.advance()

    def on_costmap(self, msg):
        if msg.frame_id == self.session:
            self.costmap_token = Time.from_msg(msg.stamp).nanoseconds
            if self.await_costmap and self.map_token == self.costmap_token:
                self.await_costmap = False
                self.node.tick()

    def advance(self):
        if (self.phase in ('idle', 'invalid') or self.map is None or self.proposal is not None or
                self.last_input not in self.updates or not self.updates[self.last_input].accepted):
            return
        bootstrap = self.reference is None
        stamps = self.updates.keys() & self.poses.keys()
        if bootstrap:
            stamps &= self.bootstrap_fixes.keys()
        now_ns = self.node.get_clock().now().nanoseconds
        max_age = round(self.node.config['max_data_age']*1e9)
        for ns in sorted(stamps, reverse=True):
            if ns <= self.last_used or not 0 <= now_ns-ns <= max_age:
                continue
            update, msg = self.updates[ns], self.poses[ns]
            if not update.accepted or update.anchor_id < 0 or update.optimization_revision != self.updates[self.last_input].optimization_revision:
                continue
            if any(not u.accepted for at, u in self.updates.items() if at > ns):
                continue
            try:
                odom = self.node.exact_odometry(update, Time.from_msg(msg.header.stamp))
                p = planar(msg.pose.pose.position, msg.pose.pose.orientation)
                covariance = [msg.pose.covariance[i] for i in (0, 7, 35)]
                if (odom is None or not close(p, Pose(*update.pose), 1e-5, 1e-5) or
                        not all(math.isfinite(v) and v >= -1e-9 for v in covariance)):
                    continue
            except (ValueError, TransformException):
                continue
            if bootstrap:
                self.propose(map_to_odom(compose(self.bootstrap_fixes[ns], odom), p), update.optimization_revision)
                return
            if update.optimization_revision != self.graph_revision:
                self.propose(self.reference, update.optimization_revision)
                return
            if self.applied is not None and not self.odometry_step_ok(odom, ns):
                self.initial_epoch_lost()
                return
            if self.valid_from is None or ns-self.scan_ns > max_age:
                self.valid_from = ns
            self.scan_ns = self.used_ns = self.last_used = ns
            self.previous_odom = self.verified_odom = odom
            self.verified = map_to_odom(compose(self.reference, p), odom)
            self.applied = update
            self.phase, self.reason = 'track', 'tracking'
            self.node.covariance = covariance
            self.node.pose_received = time.monotonic()
            self.node.odom_at_match = planar_tuple(odom)
            self.node.unmatched_motion.reset(self.node.odom_at_match)
            self.node.unmatched_path = self.node.unmatched_rotation = 0.
            self.check_revisit(ns, p)
            self.node.tick()
            break

    def check_revisit(self, ns, graph_pose):
        if self.revisit_job is not None and self.revisit_job[-1].done():
            stamp, original, predicted, points, seq, job = self.revisit_job
            self.revisit_job = None
            try:
                match, _ = job.result()
            except (ValueError, ArithmeticError, RuntimeError):
                match = None
            if (seq != self.generation or ns-stamp > 2_500_000_000 or match is None or
                    self.map.score(match, points) - self.map.score(predicted, points) < .055 or
                    close(predicted, match, self.map.resolution*.5, math.radians(1.5))):
                self.revisit_samples.clear()
            else:
                candidate = map_to_odom(match, original)
                if self.revisit_samples:
                    last_stamp, _, last = self.revisit_samples[-1]
                    if stamp-last_stamp > 2_500_000_000 or not close(
                            compose(last, original), match, .08, math.radians(3)):
                        self.revisit_samples.clear()
                self.revisit_samples.append((stamp, original, candidate))
                if len(self.revisit_samples) == 3:
                    _, first, _ = self.revisit_samples[0]
                    if not close(first, original, .10, math.radians(6)):
                        self.revisit_count += 1
                        self.propose(candidate, self.graph_revision)
                        return
        scan = self.scans.get(ns)
        if self.revisit_job is not None or scan is None or ns < self.next_revisit:
            return
        self.next_revisit = ns + 1_000_000_000
        points = scan_endpoints(scan)
        predicted = compose(self.reference, graph_pose)
        # A weak or absent original-map overlap never interrupts the live mapper.
        if self.map.score(predicted, points) < .30:
            self.revisit_samples.clear()
            return
        job = self.search_worker.submit(self.map.search, predicted, points, self.LOCAL_RADIUS, self.LOCAL_ANGLE, local=True)
        self.revisit_job = ns, graph_pose, predicted, points, self.generation, job

    def status(self, now_ns):
        if self.reference is None and self.phase == 'track':
            return 'waiting_for_live_slam_match'
        return super().status(now_ns)

    def graph_fields(self):
        update = self.applied
        return dict(saved_graph_epoch=self.graph_epoch, saved_graph_revision=self.graph_revision,
                    saved_graph_anchor=update.anchor_id if update else None,
                    saved_graph_anchor_pose=update.anchor_pose if update else None,
                    saved_reference_corrections=self.revisit_count)
