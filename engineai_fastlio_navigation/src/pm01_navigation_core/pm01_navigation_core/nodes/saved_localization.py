"""Refine an initial-pose hint and qualify AMCL against the original saved map."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import math
import time

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import SetInitialPose
from rclpy.time import Time
from std_srvs.srv import Empty
from tf2_ros import TransformException

from pm01_navigation_core.localization.map_alignment import (
    Pose, SavedMap, compose, map_to_odom, scan_endpoints, wrap, yaw_from_quaternion)


def planar(position, q):
    return Pose(position.x, position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))


def close(a, b, distance, angle):
    return math.hypot(a.x-b.x, a.y-b.y) <= distance and abs(wrap(a.yaw-b.yaw)) <= angle


class SavedLocalization:
    LOCAL_RADIUS = .30
    LOCAL_ANGLE = math.radians(10)
    HINT_PROMPT_NS = 2_500_000_000

    def __init__(self, node):
        self.node = node
        self.map = self.hint = self.scan = None
        self.phase, self.reason = 'idle', 'waiting_for_initial_pose'
        self.scan_ns = self.used_ns = self.seed_ns = -1
        self.search_from = self.candidate = self.expected = self.verified = None
        self.amcl_msg = None
        self.amcl_alignment = None
        self.generation = 0
        self.valid_from = None
        self.confirmations = self.failures = 0
        self.verified_odom = self.pending_alignment = None
        self.candidate_ns = -1
        self.recovery_anchor = None
        self.previous_odom = None
        self.jump = None
        self.check_reason = None
        self.delta_m = self.delta_yaw = None
        self.predicted_score = None
        self.score = None
        self.next_search = self.next_request = 0
        self.odom_stamps = deque(maxlen=32)
        self.last_jump = None
        self.search_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="saved-map-search")
        self.job = None
        self.hint_id = 0
        self.request = None
        self.publisher = node.create_publisher(PoseWithCovarianceStamped, '/pm01/amcl_initialpose', 10)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial_pose, 10)
        node.create_service(SetInitialPose, '/set_initial_pose', self.initial_pose_service)
        self.force = node.create_client(Empty, '/request_nomotion_update')

    def initial_pose_service(self, request, response):
        self.initial_pose(request.pose)
        return response

    def initial_pose(self, msg):
        if msg.header.frame_id != 'map' or self.phase == 'invalid':
            return
        try:
            hint = planar(msg.pose.pose.position, msg.pose.pose.orientation)
        except ValueError:
            return
        self.hint_id += 1
        self.recovery_anchor = None
        self.previous_odom = None
        self.jump = None
        self.hint = hint
        self.search_from = self.candidate = self.amcl_msg = None
        self.pending_alignment = None
        self.check_reason = self.delta_m = self.delta_yaw = None
        self.predicted_score = None
        hint_time = Time.from_msg(msg.header.stamp)
        now_ns = self.node.get_clock().now().nanoseconds
        if hint_time.nanoseconds > 0 and 0 <= now_ns-hint_time.nanoseconds <= self.node.config['max_data_age']*1e9:
            try:
                self.search_from = map_to_odom(hint, self.odometry(hint_time))
            except (TransformException, ValueError):
                pass
        self.phase, self.reason = 'search', 'matching_saved_initial_pose'
        self.used_ns = max(self.used_ns, now_ns)
        self.valid_from, self.score, self.next_search = None, None, 0
        self.confirmations = self.failures = 0
        self.node.tick()

    def load(self, msg):
        info, origin = msg.info, msg.info.origin
        p = planar(origin.position, origin.orientation)
        geometry = (p.x, p.y, p.yaw)
        cells = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        if self.map is not None:
            if (self.map.resolution != info.resolution or self.map.origin != geometry or
                    not np.array_equal(self.map.cells, cells)):
                self.map, self.phase, self.reason = None, 'invalid', 'saved_map_changed_restart_required'
                self.valid_from = None
            return
        if self.phase != 'invalid':
            self.map = SavedMap(cells, info.resolution, geometry)

    def amcl_pose(self, msg):
        ns = Time.from_msg(msg.header.stamp).nanoseconds
        if (self.phase not in ('confirm', 'track', 'recover') or ns <= self.seed_ns or
                (self.amcl_msg and ns <= Time.from_msg(self.amcl_msg.header.stamp).nanoseconds)):
            return False
        self.amcl_msg = msg
        return True

    def odometry(self, when):
        tf = self.node.tf.lookup_transform('odom', 'navigation_base', when).transform
        return planar(tf.translation, tf.rotation)

    def request_update(self):
        now = time.monotonic()
        if (now >= self.next_request and self.force.service_is_ready() and
                (self.request is None or self.request.done())):
            self.request = self.force.call_async(Empty.Request())
            self.next_request = now+.4

    def send_seed(self, scan, pose, odom, ns):
        if not self.publisher.get_subscription_count():
            self.reason = 'waiting_for_amcl_receiver'
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = 'map', scan.header.stamp
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose.x, pose.y
        msg.pose.pose.orientation.z = math.sin(pose.yaw/2)
        msg.pose.pose.orientation.w = math.cos(pose.yaw/2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .12**2
        msg.pose.covariance[35] = math.radians(6)**2
        self.publisher.publish(msg)
        self.expected = map_to_odom(pose, odom)
        self.phase, self.reason = 'confirm', 'confirming_saved_pose'
        self.valid_from = self.pending_alignment = None
        self.seed_ns, self.amcl_msg, self.amcl_alignment, self.confirmations = ns, None, None, 0
        self.failures = 0
        self.request_update()

    def search(self, scan, points, odom, ns):
        if self.search_from is None:
            self.search_from = map_to_odom(self.hint, odom)
        if ns < self.next_search:
            return
        if self.job is not None:
            return
        self.next_search = ns+400_000_000
        local = self.recovery_anchor is not None
        radius = self.node.config['saved_search_radius_m']
        angle = self.node.config['saved_search_yaw_rad']
        self.job = (self.hint_id, self.phase, scan, odom, ns, self.search_worker.submit(
            self.map.search, compose(self.recovery_anchor or self.search_from, odom), points,
            min(radius, self.LOCAL_RADIUS) if local else radius,
            min(angle, self.LOCAL_ANGLE) if local else angle, local=local))

    def close(self):
        self.search_worker.shutdown(wait=True, cancel_futures=True)

    def finish_search(self):
        if self.job is None or not self.job[-1].done():
            return
        hint_id, phase, scan, odom, ns, future = self.job
        self.job = None
        if hint_id != self.hint_id or phase != self.phase:
            return
        now = self.node.get_clock().now().nanoseconds
        if not 0 <= now-ns <= round(self.node.config['max_data_age']*1e9):
            return
        try:
            estimate, reason = future.result()
        except Exception as exc:
            self.node.get_logger().error(f'Saved-map search failed: {exc}')
            self.candidate, self.reason = None, 'saved_search_failed'
            return
        if estimate is None:
            self.candidate = None
            if phase == 'search':
                self.reason = reason
            return
        if self.recovery_anchor and (not close(estimate, compose(self.recovery_anchor, odom),
                                               self.LOCAL_RADIUS, self.LOCAL_ANGLE)
                                     or not self.check_jump_candidate(estimate, odom)):
            self.candidate = None
            return
        tolerance, angle = (.10, math.radians(4)) if phase == 'recover' else (.18, math.radians(6))
        fresh_candidate = 0 < ns-self.candidate_ns <= 1_000_000_000
        if self.candidate and fresh_candidate and close(estimate, compose(self.candidate, odom), tolerance, angle):
            self.send_seed(scan, estimate, odom, ns)
        else:
            self.candidate, self.candidate_ns = map_to_odom(estimate, odom), ns
            if phase == 'search':
                self.reason = 'matching_saved_initial_pose'

    def recover_tracking(self, scan, points, odom, ns, alignment, certain, near, plausible):
        """Keep small discrepancies local. A raw AMCL jump cannot authorize motion."""
        if self.phase == 'track':
            self.recovery_anchor = self.verified
            self.phase = 'recover'
            self.candidate = self.pending_alignment = None
            self.failures = self.confirmations = self.next_search = 0
            self.hint_id += 1
        self.failures += 1
        self.request_update()
        supported = self.score >= .48
        if certain and plausible and not near:
            self.predicted_score = self.map.score(compose(self.verified, odom), points)
            supported = self.score >= .52 and self.score-self.predicted_score >= .055
        if certain and plausible and supported:
            consistent = self.pending_alignment is not None and close(
                compose(alignment, odom), compose(self.pending_alignment, odom), .10, math.radians(4))
            if not consistent:
                self.pending_alignment, self.confirmations = alignment, 0
            self.confirmations += 1
            if self.confirmations >= 3:
                return True
        else:
            self.pending_alignment, self.confirmations = None, 0

        if (not certain or not near or not len(points) or self.failures >= 3 or
                ns-self.scan_ns > self.node.config['max_data_age']*1e9):
            self.valid_from = None
            self.reason = ('saved_pose_needs_hint' if ns-self.scan_ns >= self.HINT_PROMPT_NS
                           else 'recovering_saved_tracking')
        self.search(scan, points, odom, ns)
        return False

    def retry_search(self, ns):
        self.candidate = self.pending_alignment = None
        self.confirmations = self.failures = 0
        self.hint_id += 1
        if self.recovery_anchor is None:
            self.phase, self.reason = 'search', 'matching_saved_initial_pose'
        else:
            self.phase = 'recover'
            self.reason = 'saved_pose_needs_hint' if ns-self.scan_ns >= self.HINT_PROMPT_NS else 'recovering_saved_tracking'

    def odometry_step_ok(self, odom, ns):
        previous = self.previous_odom
        if previous is None or close(odom, previous, .45, math.radians(20)):
            return True
        # Scan delivery can skip over a turn. Check actual intervening odometry
        # measurements at their own stamps before declaring a discontinuity.
        last_ns = self.used_ns
        if ns > last_ns:
            stamps = [t for t in self.odom_stamps if last_ns < t < ns]
            if stamps:
                try:
                    for stamp in stamps:
                        sample = self.odometry(Time(nanoseconds=stamp))
                        if stamp-last_ns > 250_000_000 or not close(sample, previous, .45, math.radians(20)):
                            break
                        last_ns, previous = stamp, sample
                    else:
                        if ns-last_ns <= 250_000_000 and close(odom, previous, .45, math.radians(20)):
                            return True
                except (TransformException, ValueError):
                    pass
        self.last_jump = (ns, round((ns-self.used_ns)*1e-9, 3),
                          round(math.hypot(odom.x-self.previous_odom.x, odom.y-self.previous_odom.y), 3),
                          round(math.degrees(wrap(odom.yaw-self.previous_odom.yaw)), 2))
        return False

    def check_jump_candidate(self, pose, odom):
        if self.jump is None:
            return True
        old_odom, first_suspect, frozen_alignment = self.jump
        # A single outlier may already have disappeared. Otherwise require
        # overlap with both predictions: unchanged odometry, and a stationary
        # robot across the disputed step. Transport both by subsequent motion.
        before = compose(frozen_alignment, old_odom)
        return close(pose, compose(map_to_odom(before, first_suspect), odom),
                     self.LOCAL_RADIUS, self.LOCAL_ANGLE)

    def observe(self):
        self.finish_search()
        scan = self.scan
        if scan is None or self.phase in ('idle', 'invalid') or self.map is None:
            return
        when = Time.from_msg(scan.header.stamp)
        ns = when.nanoseconds
        age = self.node.get_clock().now().nanoseconds-ns
        if (ns <= self.used_ns or not 0 <= age <= round(self.node.config['max_data_age']*1e9) or
                scan.header.frame_id != 'navigation_base'):
            return
        try:
            odom = self.odometry(when)
        except (TransformException, ValueError):
            return  # Retry the same pending measurement when its odometry arrives.
        if (self.verified is not None and (self.phase == 'track' or self.recovery_anchor is not None)
                and not self.odometry_step_ok(odom, ns)):
            if self.jump is None:
                self.jump = (self.previous_odom, odom, self.recovery_anchor or self.verified)
            self.recovery_anchor = self.recovery_anchor or self.verified
            self.retry_search(ns)
            self.valid_from = None
            self.check_reason = 'odometry_discontinuity'
            self.amcl_msg = self.amcl_alignment = None
            self.next_search = 0
        if self.jump is not None:
            before, suspect, anchor = self.jump
            if before != suspect and close(odom, before, .10, math.radians(4)):
                # The discontinuous sample was transient; still require a fresh
                # bounded match and independent confirmations before publishing.
                self.jump = (before, before, anchor)
        self.previous_odom = odom
        self.used_ns = ns
        if self.phase == 'track' and ns-self.scan_ns > round(self.node.config['max_data_age']*1e9):
            self.valid_from = None
        points = scan_endpoints(scan)
        if self.phase == 'recover' and self.jump is not None:
            if ns-self.scan_ns >= self.HINT_PROMPT_NS:
                self.reason = 'saved_pose_needs_hint'
            self.search(scan, points, odom, ns)
            return
        if self.phase == 'search':
            self.search(scan, points, odom, ns)
            return
        if self.phase == 'confirm':
            self.request_update()
        msg = self.amcl_msg
        if msg is None:
            if self.phase == 'recover':
                self.search(scan, points, odom, ns)
                if ns-self.scan_ns >= self.HINT_PROMPT_NS:
                    self.reason = 'saved_pose_needs_hint'
            elif ns-self.seed_ns > 3_000_000_000:
                self.retry_search(ns)
            return
        pose_time = Time.from_msg(msg.header.stamp)
        if pose_time.nanoseconds > ns:
            return
        # A stationary AMCL pose can outlive the TF buffer. Cache its exact-time
        # transform and check each new scan using the new scan's own odometry.
        if self.amcl_alignment is None or self.amcl_alignment[0] != pose_time.nanoseconds:
            try:
                alignment = map_to_odom(planar(msg.pose.pose.position, msg.pose.pose.orientation),
                                        self.odometry(pose_time))
                self.amcl_alignment = (pose_time.nanoseconds, alignment)
            except (TransformException, ValueError):
                self.request_update()
                return
        alignment = self.amcl_alignment[1]
        pose = compose(alignment, odom)
        self.score = self.map.score(pose, points)
        covariance = [msg.pose.covariance[i] for i in (0, 7, 35)]
        certain = (all(math.isfinite(v) and v >= -1e-9 for v in covariance) and
                   max(covariance[:2]) <= self.node.config['max_position_std']**2 and
                   covariance[2] <= self.node.config['max_yaw_std']**2)
        structure = self.map.has_structure(pose, points)
        tracking = self.phase in ('track', 'recover')
        reference = self.verified if tracking else self.expected
        predicted = compose(reference, odom)
        live_tolerance = max(.10, 2*self.map.resolution)
        near = close(pose, predicted, live_tolerance, math.radians(4))
        plausible = close(pose, predicted, self.LOCAL_RADIUS, self.LOCAL_ANGLE)
        self.delta_m = math.hypot(pose.x-predicted.x, pose.y-predicted.y)
        self.delta_yaw = abs(wrap(pose.yaw-predicted.yaw))
        self.predicted_score = None
        self.check_reason = 'consistent'
        if not certain:
            self.check_reason = 'amcl_uncertain'
        elif not len(points):
            self.check_reason = 'insufficient_scan'
        elif not structure:
            self.check_reason = 'insufficient_fixed_structure'
        elif self.score < .48:
            self.check_reason = 'low_scan_score'
        elif not near:
            self.check_reason = 'alignment_shift'
        if tracking:
            if not (self.phase == 'track' and certain and structure and near and self.score >= .48 and self.valid_from is not None):
                if not self.recover_tracking(scan, points, odom, ns, alignment, certain and structure, near, plausible):
                    return
        elif (not certain or not structure or self.score < .48 or not plausible or
              not self.check_jump_candidate(pose, odom) or
              (self.search_from and not self.recovery_anchor and not close(
                  pose, compose(self.search_from, odom), self.node.config['saved_search_radius_m'],
                  self.node.config['saved_search_yaw_rad'])) or
              (self.recovery_anchor and (not near or not close(pose, compose(self.recovery_anchor, odom),
                                                         self.LOCAL_RADIUS, self.LOCAL_ANGLE)))):
            self.failures += 1
            self.valid_from, self.confirmations = None, 0
            self.phase, self.reason = 'confirm', 'saved_scan_mismatch' if len(points) else 'saved_scan_insufficient'
            self.expected = reference
            if self.failures >= 3:
                self.retry_search(ns)
            return
        self.failures = 0
        if self.phase == 'confirm':
            self.confirmations += 1
            self.reason = 'confirming_saved_pose'
            if self.confirmations < 3:
                return
        if self.valid_from is None:
            if self.verified is None or not close(pose, compose(self.verified, odom), live_tolerance, math.radians(4)):
                self.generation += 1
            self.valid_from = ns
        self.jump = None
        self.verified_odom = odom
        self.candidate = self.pending_alignment = None
        self.recovery_anchor = None
        self.verified = self.search_from = alignment
        self.phase, self.reason, self.scan_ns = 'track', 'tracking', ns

    def status(self, now_ns):
        if self.reason == 'tracking' and not 0 <= now_ns-self.scan_ns <= round(1e9*self.node.config['max_data_age']):
            return 'saved_scan_stale'
        return self.reason
