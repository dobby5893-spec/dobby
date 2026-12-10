#!/usr/bin/env python3
"""Exercise the real Explorer and Manager with heartbeat-only loss in one isolated DDS domain."""

import argparse
import array
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import rclpy
from frontier_exploration_ros2.msg import FloorMapSnapshot, FloorParticipant, FloorSession
from frontier_exploration_ros2.srv import ControlExploration
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from octomap_msgs.msg import Octomap
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--domain', type=int, required=True)
    args = parser.parse_args()
    if not 1 <= args.domain <= 101:
        parser.error('choose an unused isolated ROS domain from 1 to 101')
    args.output.mkdir(parents=True, exist_ok=False)

    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')
    rclpy.init(domain_id=args.domain, args=[])
    node = rclpy.create_node('floor_session_recovery_fixture')
    workspace = Path.cwd()
    fixture = args.output / 'synthetic.ot'
    subprocess.run([str(workspace / 'build/go2_multifloor_exploration/make_stair_fixture'),
                    str(fixture)], check=True)
    tree_data = array.array('b', fixture.read_bytes().split(b'\ndata\n', 1)[1])
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    manager_out = None
    explorer_ack = None
    allow_manager = True
    allow_explorer = True
    producer = str(uuid.uuid4())
    generation = 0

    session_to_explorer = node.create_publisher(FloorSession, '/probe/session_to_explorer', 5)
    ack_to_manager = node.create_publisher(FloorParticipant, '/probe/participants_to_manager', 5)
    map_pub = node.create_publisher(Octomap, '/octomap_full', durable)
    floor_pub = node.create_publisher(OccupancyGrid, '/map_floor', durable)
    pair_pub = node.create_publisher(FloorMapSnapshot, '/map_floor/snapshot', durable)
    tf_pub = node.create_publisher(TFMessage, '/tf', 20)
    control_client = node.create_client(ControlExploration, '/control_exploration')

    def session_received(message):
        nonlocal manager_out
        manager_out = message
        if allow_manager:
            session_to_explorer.publish(message)

    def ack_received(message):
        nonlocal explorer_ack
        explorer_ack = message
        if allow_explorer:
            ack_to_manager.publish(message)

    node.create_subscription(FloorSession, '/probe/session_from_manager', session_received, 5)
    node.create_subscription(FloorParticipant, '/probe/explorer_ack', ack_received, 5)

    def publish_inputs():
        nonlocal generation
        stamp = node.get_clock().now().to_msg()
        transforms = []
        for child, z in [('base_link', .21), ('base_footprint', 0.)]:
            transform = TransformStamped()
            transform.header.frame_id = 'map'
            transform.header.stamp = stamp
            transform.child_frame_id = child
            transform.transform.translation.x = -.8
            transform.transform.translation.z = z
            transform.transform.rotation.w = 1.
            transforms.append(transform)
        tf_pub.publish(TFMessage(transforms=transforms))
        octree = Octomap()
        octree.header.frame_id = 'map'
        octree.header.stamp = stamp
        octree.id, octree.binary, octree.resolution = 'OcTree', False, .05
        octree.data = tree_data
        map_pub.publish(octree)
        floor = OccupancyGrid()
        floor.header = octree.header
        floor.info.resolution = .1
        floor.info.width, floor.info.height = 60, 40
        floor.info.origin.orientation.w = 1.
        floor.info.origin.position.x = floor.info.origin.position.y = -2.
        floor.data = [0] * (60 * 40)
        floor_pub.publish(floor)
        ack = FloorParticipant(role=FloorParticipant.SLICE, instance_id=producer, idle=True)
        if manager_out is not None:
            s = manager_out
            floor.info.origin.position.z = s.floor_z
            ack.task_id, ack.floor_session_id = s.task_id, s.floor_session_id
            ack.generation, ack.phase = s.generation, s.phase
            ack.recovery_sequence, ack.paused = s.recovery_sequence, s.paused
            generation += 1
            pair_pub.publish(FloorMapSnapshot(
                floor_map=floor, octomap=octree, floor_map_generation=generation,
                octomap_generation=generation, source_octomap_generation=generation,
                task_id=s.task_id, floor_session_id=s.floor_session_id,
                session_generation=s.generation, map_producer=producer))
        ack_to_manager.publish(ack)

    node.create_timer(.12, publish_inputs)
    explorer = workspace / 'install/frontier_exploration_ros2/lib/frontier_exploration_ros2/frontier_explorer'
    manager = workspace / 'install/go2_multifloor_exploration/lib/go2_multifloor_exploration/multifloor_manager'
    with (args.output / 'explorer.log').open('w') as explorer_log, (args.output / 'manager.log').open('w') as manager_log:
        processes = [
            subprocess.Popen([str(explorer), '--ros-args', '-p', 'managed_floor_sessions:=true',
                '-p', 'autostart:=false', '-p', 'geometry_scoring_enabled:=false',
                '-p', 'map_topic:=/map_floor', '-p', 'robot_base_frame:=base_link',
                '-r', '/multifloor/floor_session:=/probe/session_to_explorer',
                '-r', '/multifloor/session_participant:=/probe/explorer_ack'],
                stdout=explorer_log, stderr=subprocess.STDOUT, start_new_session=True),
            subprocess.Popen([str(manager), '--ros-args', '-p', 'timer_period_s:=0.2',
                '-p', 'floor_slice_settle_s:=0.3',
                '-r', '/multifloor/floor_session:=/probe/session_from_manager',
                '-r', '/multifloor/session_participant:=/probe/participants_to_manager'],
                stdout=manager_log, stderr=subprocess.STDOUT, start_new_session=True),
        ]
        try:
            def logs():
                return (args.output / 'manager.log').read_text()

            def pump_for(seconds, condition=lambda: False):
                deadline = time.monotonic()+seconds
                while time.monotonic()<deadline:
                    assert all(proc.poll() is None for proc in processes), logs()
                    rclpy.spin_once(node, timeout_sec=.05)
                    if condition():
                        return True
                return condition()

            assert pump_for(18, lambda: 'Explorer running for floor' in logs()), logs()
            original = (manager_out.task_id, manager_out.floor_session_id, manager_out.generation)
            for sequence, stopped in enumerate(('manager', 'explorer', 'manager'), 1):
                before = time.monotonic()
                allow_manager = stopped != 'manager'
                allow_explorer = stopped != 'explorer'
                assert pump_for(17, lambda: manager_out.paused and
                    manager_out.recovery_sequence == sequence and explorer_ack.paused and explorer_ack.idle), logs()
                paused_in = time.monotonic()-before
                assert paused_in >= 9.5, paused_in
                allow_manager = allow_explorer = True
                message = f'Manager recovery START accepted sequence={sequence}'
                assert pump_for(12, lambda: message in logs()), logs()
                pump_for(1)
                assert logs().count(message)==1, logs()
                stale = ControlExploration.Request(
                    action=ControlExploration.Request.ACTION_START,
                    task_id=manager_out.task_id, floor_session_id=manager_out.floor_session_id,
                    session_generation=manager_out.generation, explorer_instance=manager_out.explorer_instance,
                    command_sequence=1000000, recovery_sequence=sequence-1)
                reply=control_client.call_async(stale)
                assert pump_for(3,reply.done)
                assert not reply.result().accepted, 'stale START from the old recovery sequence was accepted'
                assert manager_out.phase==FloorSession.ACTIVE and not manager_out.paused
                assert (manager_out.task_id, manager_out.floor_session_id, manager_out.generation)==original
                print(f'{stopped} heartbeat interrupted, safely idle after {paused_in:.2f}s, '
                      f'recovered same floor via sequence {sequence} with one START', flush=True)
        finally:
            for proc in processes:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
            for proc in processes:
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
