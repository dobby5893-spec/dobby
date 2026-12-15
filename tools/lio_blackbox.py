#!/usr/bin/env python3
"""Low-rate flight recorder for the simulated localization pipeline."""
import argparse
from collections import deque
from datetime import datetime, timezone
import json
from pathlib import Path
import struct
import time

ODOM = ('/Odometry', '/fastlio/odom')
EDGES = ('camera_init->body', 'map->odom', 'odom->base_footprint')
SOURCES = ('/clock', '/imu/data', '/livox/lidar') + ODOM + EDGES


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def lidar_stamp(buffer):
    # CDR encapsulation followed by PointCloud2.header.stamp. Never
    # deserialize or retain the cloud or copy its payload into the ring.
    if len(buffer) < 12 or buffer[0] != 0 or buffer[1] not in (0, 1):
        return None
    sec, ns = struct.unpack_from('<iI' if buffer[1] else '>iI', buffer, 4)
    return sec * 1_000_000_000 + ns


def read_proc(path):
    try:
        return path.read_text().strip()
    except OSError as exc:
        return {'unavailable': exc.errno}


def snapshot():
    result = []
    for file in Path('/proc').glob('[0-9]*/comm'):
        if read_proc(file) != 'fastlio_mapping':
            continue
        root = file.parent
        threads = {}
        for task in (root / 'task').glob('[0-9]*'):
            threads[task.name] = {key: read_proc(task / key)
                                  for key in ('comm', 'wchan', 'stack')}
        result.append(dict(pid=int(root.name), status=read_proc(root / 'status'),
                           stat=read_proc(root / 'stat'), threads=threads))
    return result


class Recorder:
    def __init__(self, directory, now, probe=snapshot):
        self.directory = Path(directory)
        self.probe = probe
        self.start = self.tick = now
        self.rows = deque(maxlen=128)
        self.sink = None
        self.trigger = None
        self.latched = False
        self.streams = {key: dict(ns=None, seen=None, advanced=None, count=0,
                                  back=0, repeat=0, jumps=0) for key in SOURCES}

    def receive(self, key, stamp, now):
        if stamp is None:
            return
        src = self.streams[key]
        old = src['ns']
        src['count'] += 1
        src['seen'] = now
        if old is None or stamp > old:
            src['advanced'] = now
        if old is not None:
            src['repeat'] += stamp == old
            src['back'] += stamp < old
            src['jumps'] += stamp - old > 1_000_000_000
        src['ns'] = stamp

    def write(self, row):
        self.sink.write(json.dumps(row, separators=(',', ':')) + '\n')
        self.sink.flush()

    def sample(self, now):
        dt = now - self.tick
        if dt < .49:
            return
        row = dict(mono=now, utc=datetime.now(timezone.utc).isoformat(), streams={})
        for key, src in self.streams.items():
            row['streams'][key] = dict(src, hz=round(src['count'] / dt, 3))
            for field in ('count', 'back', 'repeat', 'jumps'):
                src[field] = 0
        self.tick = now
        self.rows.append(row)
        clock = self.streams['/clock']['advanced']
        missing = [key for key in ODOM if now - (
            self.streams[key]['advanced'] if self.streams[key]['advanced'] is not None
            else self.start) > 2.]
        if not missing:
            self.latched = False
        if self.sink:
            self.write(row)
            if now >= self.trigger + 15:
                self.close()
        elif clock is not None and now - clock < .5 and missing and not self.latched:
            self.directory.mkdir(parents=True, exist_ok=True)
            path = self.directory / f'stall_{time.time_ns()}.jsonl'
            self.sink = path.open('x', encoding='utf-8')
            self.trigger = now
            self.latched = True
            self.write(dict(trigger=now, missing=missing))
            for event in self.rows:
                if event['mono'] >= now - 60:
                    self.write(event)
            self.write(dict(processes=self.probe()))
            print(f'FAST-LIO stall {missing}, snapshot {path}', flush=True)

    def close(self):
        if self.sink:
            self.sink.close()
            self.sink = None


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, PointCloud2
    from tf2_msgs.msg import TFMessage

    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=Path.home() / '.ros' / 'lio_blackbox')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('lio_blackbox', enable_rosout=False)
    recorder = Recorder(args.output, time.monotonic())

    def transforms(msg):
        now = time.monotonic()
        for tf in msg.transforms:
            edge = tf.header.frame_id.lstrip('/') + '->' + tf.child_frame_id.lstrip('/')
            if edge in EDGES:
                recorder.receive(edge, stamp_ns(tf.header.stamp), now)

    def bind(cls, key, extract):
        def handler(msg):
            recorder.receive(key, extract(msg), time.monotonic())
        node.create_subscription(cls, key, handler, qos_profile_sensor_data,
                                 raw=cls is PointCloud2)

    bind(Clock, '/clock', lambda msg: stamp_ns(msg.clock))
    bind(PointCloud2, '/livox/lidar', lidar_stamp)
    bind(Imu, '/imu/data', lambda msg: stamp_ns(msg.header.stamp))
    for name in ODOM:
        bind(Odometry, name, lambda msg: stamp_ns(msg.header.stamp))
    node.create_subscription(TFMessage, '/tf', transforms, qos_profile_sensor_data)
    node.create_timer(.5, lambda: recorder.sample(time.monotonic()))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        recorder.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
