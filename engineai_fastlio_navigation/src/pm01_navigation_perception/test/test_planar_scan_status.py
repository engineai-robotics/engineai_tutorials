"""Exercise the real projection callback without a running ROS graph."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from pm01_navigation_perception.nodes import planar_scan


@pytest.fixture
def scanner():
    rclpy.init()
    node = planar_scan.PlanarScan()
    node.config['minimum_valid_beams'] = 1
    clock_ns = [100_000_000_000]
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(nanoseconds=clock_ns[0]))
    transform = SimpleNamespace(translation=SimpleNamespace(x=0., y=0., z=3.),
                                rotation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    node.pending.tf = SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(transform=transform))
    published = []
    node.pub = SimpleNamespace(publish=lambda msg: published.append(('scan', msg)))
    node.mapping_pub = SimpleNamespace(publish=lambda msg: published.append(('mapping', msg)))
    node.status = SimpleNamespace(publish=lambda msg: published.append(('status', msg)))

    def send(ms, z=0.):
        clock_ns[0] = 100_000_000_000 + ms * 1_000_000
        cloud = PointCloud2()
        cloud.header.stamp = Time(nanoseconds=clock_ns[0]).to_msg()
        cloud.header.frame_id = 'lidar'
        cloud.height = cloud.width = 1
        cloud.fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
                        for i, name in enumerate('xyz')]
        cloud.point_step = cloud.row_step = 12
        cloud.data = np.asarray([2., 0., z], dtype='<f4').tobytes()
        node.pending.append(cloud)
        node.update()
        return cloud.header.stamp

    try:
        yield node, send, published, clock_ns
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('mapping', [True, False])
def test_new_scan_immediately_publishes_its_source_status(scanner, mapping):
    node, send, published, _ = scanner
    node.config['publish_mapping_scan'] = mapping
    stamp = send(0)
    expected = ['scan', 'mapping', 'status'] if mapping else ['scan', 'status']
    assert [kind for kind, _ in published] == expected
    scan, status = published[0][1], published[-1][1].status[0]
    values = {value.key: json.loads(value.value) for value in status.values}
    assert status.message == 'projecting'
    assert scan.header.stamp == stamp
    assert values['cloud_stamp'] == 100.
    assert values['valid_beams'] == 1
    send(0)
    send(100)
    assert len(published) == len(expected)
    next_stamp = send(200)
    assert [kind for kind, _ in published] == expected * 2
    if mapping:
        assert published[-2][1].header.stamp == next_stamp


def test_one_sparse_frame_preserves_only_the_original_measurement_time(scanner):
    node, send, published, clock = scanner
    send(0, -1.)  # A floor-only first observation cannot initialize tracking.
    assert published[-1][1].status[0].message == 'insufficient_observed_geometry'
    send(200)
    send(400, -1.)
    status = published[-1][1].status[0]
    assert status.message == 'holding_last_valid_scan'
    values = {v.key: json.loads(v.value) for v in status.values}
    assert values['cloud_stamp'] == 100.2 and values['attempt_stamp'] == 100.4
    assert len([1 for kind, msg in published if kind == 'scan']) == 1
    clock[0] = 100_600_000_001
    node.publish_status()
    assert published[-1][1].status[0].level == b'\x01'
    send(610, -1.)
    assert published[-1][1].status[0].message == 'insufficient_observed_geometry'
    send(810)
    assert published[-1][1].status[0].message == 'projecting'
    clock[0] = 102_000_000_000
    node.publish_status()
    assert published[-1][1].status[0].level == b'\x01'
