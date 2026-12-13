"""Check that the startup rotation corrects the frame, not individual features."""
import math

import pytest

from fastlio_nav_bridge.fastlio_tf_bridge import (
    FreshAlignment, level_rotation, quaternion_from_yaw, quaternion_product, rotate_vector)


IDENTITY = (0., 0., 0., 1.)


def pitch(angle):
    return (0., math.sin(angle/2), 0., math.cos(angle/2))


def test_compensates_frame_tilt_without_flattening_body_or_wall():
    body = quaternion_product(quaternion_from_yaw(1.3), pitch(.18))
    mapped = quaternion_product(pitch(.021), body)
    correction = level_rotation(mapped, body)
    assert quaternion_product(correction, mapped) == pytest.approx(body)
    for point in ((-9., -3., 0.), (9., 3., .12), (0., 2., 1.)):
        camera = rotate_vector(pitch(.021), point)
        assert rotate_vector(correction, camera) == pytest.approx(point)
    assert level_rotation(quaternion_from_yaw(1.4), IDENTITY) == pytest.approx(IDENTITY)


def test_warmup_gap_jitter_and_reversed_quaternion_sign():
    gate = FreshAlignment()
    for n in range(39):
        assert gate.add(n/10, pitch(.02), IDENTITY) is None
    assert gate.add(4., pitch(.06), IDENTITY) is None
    assert gate.add(4., pitch(.02), IDENTITY) is None
    assert gate.add(20., pitch(.02), IDENTITY) is None
    for n in range(1, 20):
        assert gate.add(20+n/10, pitch(.02), IDENTITY) is None
    anchor = gate.add(22., pitch(.02), (0., 0., 0., -1.))
    assert anchor[0] == (0., 0., 0.)
    assert anchor[1] == pytest.approx(pitch(-.02))


@pytest.mark.parametrize('bad', [(0., 0., 0., 0.), (math.nan, 0., 0., 1.), pitch(math.pi)])
def test_invalid_attitudes_never_unlock_mapping(bad):
    gate = FreshAlignment()
    for n in range(60):
        assert gate.add(n/10, bad, IDENTITY) is None


def test_checkpoint_frame_stays_fixed_and_new_map_levels_only_once():
    from collections import deque
    from types import SimpleNamespace

    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from fastlio_nav_bridge.fastlio_tf_bridge import FastLioTfBridge
    from fastlio_nav_bridge.resume_alignment import StableAlignment

    def message(n, attitude):
        msg = Odometry()
        msg.header.stamp.sec = n//10
        msg.header.stamp.nanosec = (n % 10)*100000000
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = attitude
        return msg

    for resume in (None, dict(map_body=((0., 0., 0.), pitch(.02)),
                              world_body=((0., 0., 0.), IDENTITY))):
        bridge = object.__new__(FastLioTfBridge)
        bridge.world_history = deque()
        bridge.map_anchor = None
        bridge.resume = resume
        bridge.alignment_gate = StableAlignment() if resume else FreshAlignment()
        bridge.last_alignment_log = 100.
        anchors = []
        bridge.publish_map_anchor = lambda: anchors.append(bridge.map_anchor)
        bridge.tf_buffer = SimpleNamespace(lookup_transform=lambda *_: TransformStamped())
        bridge.tf_broadcaster = SimpleNamespace(sendTransform=lambda _: None)
        bridge.fastlio_odom_publisher = SimpleNamespace(publish=lambda _: None)
        bridge.get_logger = lambda: SimpleNamespace(info=lambda _: None)
        for n in range(100):
            world = message(n, IDENTITY)
            bridge.world_history.append(world)
            bridge.latest_local_odom = world
            assert bridge.process_fastlio(message(n, pitch(.03 if n < 90 else .25)))
            if n < (80 if resume else 40):
                assert not anchors
        assert len(anchors) == 1
        assert anchors[0][1] == pytest.approx(pitch(-.01 if resume else -.03))
