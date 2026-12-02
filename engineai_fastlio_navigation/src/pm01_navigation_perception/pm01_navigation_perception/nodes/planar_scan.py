#!/usr/bin/env python3
"""Project timestamped lidar returns into a yaw-only scan for SLAM/AMCL.

Owns odom->navigation_base, while the existing estimator still owns the full
odom->base_footprint transform. It never publishes odometry or velocity.
"""
import json
import math
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_ros import TransformBroadcaster

from pm01_navigation_core.nodes.stamped_clouds import StampedClouds
from pm01_navigation_perception.scan_projection import ranges, read_xyz, rotation, yaw


class PlanarScan(Node):
    def __init__(self):
        super().__init__('planar_scan')
        source = self.declare_parameter('input_topic', '/pm01/deskewed_points').value
        prefiltered = source == '/pm01/obstacle_points'
        defaults = dict(output_topic='/scan',
                        odom_topic='/odom', odom_frame='odom', base_frame='base_footprint',
                        scan_frame='navigation_base', beams=720, range_min=.6, range_max=12.,
                        frequency=5., max_data_age=1., minimum_valid_beams=12,
                        mapping_topic='/mapping_scan', publish_mapping_scan=True,
                        use_height_band=not prefiltered, sensor_height_band=[-.35, .35],
                        require_ground_status=prefiltered, ground_status_max_age=2.5)
        self.declare_parameters('', list(defaults.items()))
        self.config = {k: self.get_parameter(k).value for k in defaults}
        self.config['input_topic'] = source
        c = self.config
        ranges(np.empty((0, 3)), beams=c['beams'], range_min=c['range_min'], range_max=c['range_max'])
        band = c['sensor_height_band']
        if (len(band) != 2 or not np.isfinite(band).all() or band[0] >= band[1] or
                not math.isfinite(c['frequency']) or not math.isfinite(c['max_data_age']) or
                c['frequency'] <= 0 or c['max_data_age'] <= 0 or
                not 0 < c['minimum_valid_beams'] <= c['beams'] or
                len({c[k] for k in ('odom_frame', 'base_frame', 'scan_frame')}) != 3):
            raise ValueError('Invalid planar scan configuration')
        self.broadcaster = TransformBroadcaster(self)
        self.pending = StampedClouds(self, self.update, 5, reference_frame=c['scan_frame'],
                                     base_frame=c['odom_frame'])
        self.ground = None
        self.last_valid_ns = None
        self.sparse_frames = 0
        self.reason, self.details = 'waiting_for_cloud', {}
        self.pub = self.create_publisher(LaserScan, c['output_topic'], qos_profile_sensor_data)
        self.mapping_pub = self.create_publisher(LaserScan, c['mapping_topic'], qos_profile_sensor_data)
        self.status = self.create_publisher(DiagnosticArray, '/pm01/scan_status', 10)
        self.create_subscription(PointCloud2, source, self.pending.append, qos_profile_sensor_data)
        self.create_subscription(Odometry, c['odom_topic'], self.on_odom, qos_profile_sensor_data)
        if c['require_ground_status']:
            self.create_subscription(DiagnosticArray, '/pm01/ground_filter_status', self.on_ground, 10)
        self.create_timer(1./c['frequency'], self.update)
        self.create_timer(.2, self.publish_status)

    def on_odom(self, msg):
        c = self.config
        if msg.header.frame_id != c['odom_frame'] or msg.child_frame_id != c['base_frame']:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        try:
            angle = yaw(q.x, q.y, q.z, q.w)
            if not math.isfinite(p.x+p.y):
                return
        except ValueError:
            return
        tf = TransformStamped()
        tf.header = msg.header; tf.child_frame_id = c['scan_frame']
        tf.transform.translation.x, tf.transform.translation.y = p.x, p.y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(angle/2), math.cos(angle/2)
        self.broadcaster.sendTransform(tf)

    def on_ground(self, msg):
        good = bool(msg.status)
        for status in msg.status:
            values = {v.key: v.value for v in status.values}
            good &= status.message == 'filtering' and values.get('ground_valid') == 'true'
        self.ground = time.monotonic(), good

    def update(self):
        c = self.config
        now_ns = self.get_clock().now().nanoseconds
        if c['require_ground_status'] and (not self.ground or not self.ground[1] or
                time.monotonic()-self.ground[0] > c['ground_status_max_age']):
            self.reason = 'waiting_for_valid_ground_filter'
            self.last_valid_ns = None
            self.sparse_frames = 0
            return
        selected = self.pending.select(now_ns)
        if selected is None:
            if self.pending.last_used_ns < 0 or now_ns - self.pending.last_used_ns > self.pending.max_age_ns:
                self.reason = self.pending.state
            return
        msg, stamp, tf, _ = selected
        self.pending.consumed(msg, now_ns)
        try:
            q, t = tf.rotation, tf.translation
            # Rotate around the physical sensor first. Z is then a gravity-aligned
            # height relative to the sensor, independent of the odometry datum.
            points = read_xyz(msg, copy=False) @ rotation(q.x, q.y, q.z, q.w).T
            points[:, 0] += t.x
            points[:, 1] += t.y
            data = ranges(points, beams=c['beams'], range_min=c['range_min'], range_max=c['range_max'],
                          height_band=c['sensor_height_band'] if c['use_height_band'] else None)
        except (KeyError, TypeError, ValueError, BufferError) as error:
            self.reason, self.details = 'invalid_scan_input', {'error': str(error)}
            self.last_valid_ns = None
            self.publish_status()
            return
        count = int(np.isfinite(data).sum())
        self.details = dict(valid_beams=count, total_beams=c['beams'], attempt_stamp=stamp,
                            cloud_stamp=stamp, cloud_age_sec=now_ns*1e-9-stamp, unobserved_bins='NaN')
        if count < c['minimum_valid_beams']:
            self.sparse_frames += 1
            self.reason = 'insufficient_observed_geometry'
            self.publish_status()
            return
        self.sparse_frames = 0
        scan = LaserScan()
        scan.header.stamp = msg.header.stamp; scan.header.frame_id = c['scan_frame']
        scan.angle_min = -math.pi; scan.angle_increment = 2*math.pi/c['beams']
        scan.angle_max = scan.angle_min+(c['beams']-1)*scan.angle_increment
        scan.range_min, scan.range_max = c['range_min'], c['range_max']
        scan.scan_time = 1./c['frequency']; scan.ranges = data.tolist()
        self.pub.publish(scan)
        if c['publish_mapping_scan']:
            self.mapping_pub.publish(scan)
        self.last_valid_ns = self.pending.last_used_ns
        self.details['mapping_selection'] = 'tracking_observation' if c['publish_mapping_scan'] else ''
        self.reason = 'projecting'
        self.publish_status()

    def publish_status(self):
        now = self.get_clock().now()
        msg = DiagnosticArray(); msg.header.stamp = now.to_msg()
        values = dict(self.details)
        reason = self.reason
        if self.last_valid_ns is not None:
            age = now.nanoseconds - self.last_valid_ns
            values['last_valid_scan_stamp'] = self.last_valid_ns / 1e9
            if reason == 'insufficient_observed_geometry' and self.sparse_frames == 1 and (
                    0 <= age <= min(self.pending.max_age_ns, 2 * self.pending.period_ns)):
                reason = 'holding_last_valid_scan'
                values['cloud_stamp'] = self.last_valid_ns / 1e9
                values['cloud_age_sec'] = age / 1e9
            elif reason == 'projecting' and not 0 <= age <= self.pending.max_age_ns:
                reason = 'cloud_or_timestamped_tf_stale'
        status = DiagnosticStatus(name='pm01/planar_scan', message=reason,
                                  level=bytes([0 if reason in ('projecting', 'holding_last_valid_scan') else 1]))
        status.values = [KeyValue(key=k, value=json.dumps(v)) for k, v in values.items()]
        msg.status = [status]; self.status.publish(msg)


def main():
    rclpy.init(); node = PlanarScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
