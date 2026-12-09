#!/usr/bin/env python3
"""Bounded, isolated Go2 Gazebo reachability trial with JSONL observations."""

import argparse
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav2_msgs.action import NavigateToPose
from octomap_msgs.msg import Octomap
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from fastlio_nav_bridge.checkpoint_store import load_checkpoint, world_fingerprint
from frontier_exploration_ros2.msg import FloorCompletion, FloorSession


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class Trial:
    def __init__(self, node, stream, mode, probe):
        self.node = node
        self.stream = stream
        self.mode = mode
        self.probe = probe
        self.last_plan = None
        self.plan_vector = None
        self.walls_at = None
        self.walls = []
        self.fixture_goal = None
        self.fixture_goal_response = None
        self.navigator = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, node)
        self.sim = None
        self.truth = None
        self.truth_sim = None
        self.velocity = None
        self.last_cloud = None
        self.last_map = None
        self.last_localization = None
        self.localization_error = None
        self.bad_localization = 0
        self.active = set()
        self.results = {}
        self.session = None
        self.last_inventory = None
        self.floor_z = None
        self.command = None
        self.phase = 'wait_for_motion'
        self.injected_at = None
        self.injected_xyz = None
        self.saw_map_after_spawn = False
        self.faulted_pid = None
        self.fault_at = None
        self.spawn = node.create_client(SpawnEntity, '/spawn_entity')
        self.remove = node.create_client(DeleteEntity, '/delete_entity')
        self.calls = []
        durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [
            node.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data),
            node.create_subscription(Odometry, '/odom/ground_truth', self.ground_truth,
                                     qos_profile_sensor_data),
            node.create_subscription(Odometry, '/Odometry', self.localization, qos_profile_sensor_data),
            node.create_subscription(PointCloud2, '/livox/lidar', self.cloud, qos_profile_sensor_data),
            node.create_subscription(Octomap, '/octomap_full', self.octomap, durable),
            node.create_subscription(OccupancyGrid, '/map_floor', self.floor_map, durable),
            node.create_subscription(Twist, '/cmd_vel', self.cmd, qos_profile_sensor_data),
            node.create_subscription(NavPath, '/plan', self.plan, qos_profile_sensor_data),
            node.create_subscription(Header, '/planning/go2_replan_request', self.replan, durable),
            node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.nav, durable),
            node.create_subscription(FloorSession, '/multifloor/floor_session', self.floor, 10),
            node.create_subscription(FloorCompletion, '/explore/floor_completion', self.completion, durable),
        ]

    def event(self, name, **fields):
        record = dict(event=name, wall_s=time.monotonic(), sim_s=self.sim, xyz=self.truth,
                      velocity=self.velocity, cmd=self.command, map_stamp=self.last_map,
                      cloud_stamp=self.last_cloud, location_stamp=self.last_localization, **fields)
        self.stream.write(json.dumps(record) + '\n')

    def clock(self, message):
        self.sim = message.clock.sec + message.clock.nanosec * 1e-9

    def ground_truth(self, message):
        p = message.pose.pose.position
        if self.truth is not None and self.sim is not None and self.truth_sim is not None:
            prior, prior_sim = self.truth, self.truth_sim
            dt = self.sim - prior_sim
            if dt >= .1:
                self.velocity = [(p.x-prior[0])/dt, (p.y-prior[1])/dt]
                self.truth = [p.x, p.y, p.z]
                self.truth_sim = self.sim
        else:
            self.truth = [p.x, p.y, p.z]
            self.truth_sim = self.sim

    def localization(self, message):
        self.last_localization = stamp(message.header)
        if self.truth is None:
            return
        p = message.pose.pose.position
        estimate = [p.x, p.y, p.z]
        self.localization_error = math.dist(estimate, self.truth)
        bad = not math.isfinite(self.localization_error) or self.localization_error > 100.
        self.bad_localization = self.bad_localization + 1 if bad else 0
        if self.bad_localization == 5:
            self.event('localization_diverged', estimated_xyz=estimate if not bad or
                       all(math.isfinite(v) for v in estimate) else None)

    def cloud(self, message):
        self.last_cloud = stamp(message.header)

    def octomap(self, message):
        if message.data:
            self.last_map = stamp(message.header)
            if self.injected_at is not None and not self.saw_map_after_spawn and self.last_map >= self.injected_at:
                self.saw_map_after_spawn = True
                self.event('first_map_message_after_spawn')

    def cmd(self, message):
        self.command = [message.linear.x, message.linear.y, message.angular.z]

    def plan(self, message):
        if message.poses:
            self.last_plan = self.sim
            origin = message.poses[0].pose.position
            for entry in message.poses[1:]:
                p = entry.pose.position
                delta = p.x - origin.x, p.y - origin.y
                if math.hypot(*delta) >= .5:
                    self.plan_vector = delta
                    break
        self.event('nav_plan', waypoints=len(message.poses), stamp=stamp(message.header))

    def replan(self, message):
        if stamp(message) > 0.:
            self.event('controller_replan', stamp=stamp(message))

    def nav(self, message):
        for item in message.status_list:
            goal = bytes(item.goal_info.goal_id.uuid).hex()
            status = item.status
            if self.results.get(goal) == status:
                continue
            self.results[goal] = status
            if status == GoalStatus.STATUS_EXECUTING:
                self.active.add(goal)
            elif status >= GoalStatus.STATUS_SUCCEEDED:
                self.active.discard(goal)
            self.event('nav_status', goal=goal, status=status)

    def floor(self, message):
        self.floor_z = message.floor_z
        key = (message.floor_session_id, message.generation, message.phase)
        if key != self.session:
            self.session = key
            self.event('floor_session', session=key, floor=message.floor_z)

    def floor_map(self, message):
        now = self.sim
        if now is None or (self.last_inventory is not None and now-self.last_inventory < 5.):
            return
        self.last_inventory = now
        unknown = message.data.count(-1)
        self.event('raw_floor_inventory', unknown_cells=unknown,
                   unknown_area_m2=unknown*message.info.resolution**2,
                   floor_height=message.info.origin.position.z)

    def completion(self, message):
        self.event('floor_completion', report=message.report_id, status=message.completion_status,
                   revoked=message.revoked, region_count=message.region_count,
                   remaining_area=message.remaining_area, residual_area=message.residual_area,
                   transition_area=message.transition_area)

    def spawn_box(self, name, x, y, z, dimensions):
        request = SpawnEntity.Request()
        request.name = name
        request.reference_frame = 'world'
        request.initial_pose.position.x = x
        request.initial_pose.position.y = y
        request.initial_pose.position.z = z
        request.initial_pose.orientation.w = 1.
        request.xml = (
            f"<sdf version='1.6'><model name='{name}'><static>true</static>"
            f"<link name='body'><collision name='solid'><geometry><box><size>{dimensions}</size>"
            "</box></geometry></collision><visual name='surface'><geometry>"
            f"<box><size>{dimensions}</size></box></geometry></visual></link></model></sdf>")
        return self.spawn.call_async(request)

    def insert_obstacle(self, direction, distance=.8):
        speed = math.hypot(*direction)
        x, y, z = self.truth
        dx, dy = (v/speed for v in direction)
        self.injected_xyz = [x + distance*dx, y + distance*dy, z + .09]
        self.phase = 'waiting_for_spawn'
        dimensions = '.24 .25 .60' if self.probe == 'narrow' else '.36 .36 .60'
        future = self.spawn_box('reachability_test_box', *self.injected_xyz, dimensions)
        self.calls.append(future)
        future.add_done_callback(self.spawned)
        self.event('spawn_requested', obstacle=self.injected_xyz, probe=self.probe,
                   candidate_plan_at=self.last_plan)

    def prepare_narrow_fixture(self):
        if not self.walls and self.spawn.service_is_ready():
            self.walls = [
                self.spawn_box(f'reachability_corridor_wall_{i}', .45, y, .6, '1.9 .09 1.2')
                for i, y in enumerate((-.29, .29))
            ]
        if self.walls and self.walls_at is None and all(f.done() for f in self.walls):
            success = all(f.result().success for f in self.walls)
            self.event('narrow_fixture', width=.49, axis='x', success=success)
            if not success:
                self.phase = 'fixture_failed'
                return
            self.walls_at = self.sim
        if (self.walls_at is not None and self.sim - self.walls_at >= 15. and
                self.last_map and self.last_map > self.walls_at and not self.fixture_goal and
                self.navigator.server_is_ready()):
            try:
                feet = self.tf.lookup_transform('map', 'base_footprint', Time())
            except TransformException:
                return
            floor_z = self.floor_z if self.floor_z is not None else feet.transform.translation.z
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = 1.95
            goal.pose.pose.position.z = floor_z
            goal.pose.pose.orientation.w = 1.
            self.fixture_goal = self.navigator.send_goal_async(goal)
            self.event('narrow_goal_requested', target=[1.95, 0., floor_z])
        if (self.fixture_goal and self.fixture_goal.done() and self.fixture_goal_response is None):
            self.fixture_goal_response = self.fixture_goal.result()
            if not self.fixture_goal_response.accepted:
                self.event('narrow_goal_rejected')
                self.phase = 'fixture_failed'

    def spawned(self, future):
        reply = future.result()
        self.event('spawn_result', success=reply.success, detail=reply.status_message,
                   obstacle=self.injected_xyz)
        self.phase = 'obstacle_present' if reply.success else 'spawn_failed'
        if reply.success:
            self.injected_at = self.sim

    def update_probe(self, launch, log):
        if self.mode != 'dynamic' or self.probe == 'observe' or self.sim is None:
            return
        speed = math.hypot(*self.velocity) if self.velocity else 0.
        moving = bool(self.active) and .07 < speed < .35
        if self.phase == 'wait_for_motion':
            if self.probe == 'narrow':
                self.prepare_narrow_fixture()
                if (self.truth and self.active and self.spawn.service_is_ready() and
                        .16 <= self.truth[0] <= .8 and abs(self.truth[1]) < .13 and speed > .025):
                    self.insert_obstacle((1., 0.), distance=.55)
            elif self.probe == 'before_motion':
                if (self.active and self.plan_vector and self.last_plan is not None and
                        self.sim - self.last_plan <= .35 and speed < .025 and
                        self.spawn.service_is_ready() and self.truth):
                    self.insert_obstacle(self.plan_vector, distance=.75)
            elif moving and self.spawn.service_is_ready():
                self.insert_obstacle(self.velocity)
        elif self.phase == 'obstacle_present' and self.sim - self.injected_at >= 10. and self.remove.service_is_ready():
            self.phase = 'obstacle_removing'
            request = DeleteEntity.Request()
            request.name = 'reachability_test_box'
            future = self.remove.call_async(request)
            self.calls.append(future)
            future.add_done_callback(self.removed)
        elif self.phase == 'obstacle_removed' and moving and self.sim - self.removed_at >= 3.:
            fault_node = {
                'before_motion': 'fastlio_tf_bridge',
                'lidar_relay': 'fastlio_lidar_frame_relay',
            }.get(self.probe, 'octomap_server_node')
            match = re.search(rf'\[{fault_node}-\d+\]: process started with pid \[(\d+)\]',
                              log.read_text(errors='replace'))
            if match:
                pid = int(match[1])
                try:
                    status = Path(f'/proc/{pid}/status').read_text()
                    if os.getpgid(pid) != launch.pid and f'PPid:\t{launch.pid}\n' not in status:
                        self.event('stale_map_probe_unavailable', reason='publisher_not_owned_by_launch')
                        self.phase = 'done'
                        return
                    os.kill(pid, signal.SIGSTOP)
                except (OSError, ValueError) as error:
                    self.event('stale_map_probe_unavailable', reason=str(error))
                    self.phase = 'done'
                    return
                self.faulted_pid, self.fault_at = pid, self.sim
                self.event('publisher_paused', publisher=fault_node)
                self.phase = 'map_paused'
        elif self.phase == 'map_paused' and self.sim - self.fault_at >= 6.:
            self.continue_publisher()
            self.event('publisher_resumed')
            self.phase = 'done'

    def removed(self, future):
        reply = future.result()
        self.event('remove_result', success=reply.success, detail=reply.status_message)
        self.removed_at = self.sim
        self.phase = 'obstacle_removed' if reply.success else 'remove_failed'

    def continue_publisher(self):
        if self.faulted_pid is not None:
            try:
                os.kill(self.faulted_pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
            self.faulted_pid = None


def summarize_trial(output):
    """Write observed counts and report IDs for the bounded trial."""
    with (output / 'events.jsonl').open() as stream:
        events = [json.loads(line) for line in stream]
    launch = (output / 'launch.log').read_text(errors='replace')
    launch = re.sub(r'\x1b\[[0-9;]*m', '', launch)

    def regions(pattern):
        matches = re.findall(pattern, launch)
        return {'records': len(matches), 'area_m2': round(sum(float(area) for area in matches), 6)}

    def report_ids(pattern):
        return sorted(set(re.findall(pattern, launch)))

    goals = {}
    for event in events:
        if event['event'] == 'nav_status':
            goals.setdefault(event['goal'], set()).add(event['status'])
    blocked = [line for line in launch.splitlines() if
               'handoff withheld' in line or 'Floor handoff blocked:' in line or
               'exhausted approaches' in line]
    raw_inventory = [event for event in events if event['event'] == 'raw_floor_inventory']
    final_inventory = raw_inventory[-1] if raw_inventory else None
    summary = {
        'stop_reason': (output / 'stop-reason').read_text().strip(),
        'nav_goals_seen': len(goals),
        'nav_goals_executed': sum(GoalStatus.STATUS_EXECUTING in states for states in goals.values()),
        'nav_goals_succeeded': sum(GoalStatus.STATUS_SUCCEEDED in states for states in goals.values()),
        'provisional': regions(r'Provisional ingress .*? area=(\d+\.\d+)'),
        'review_attempts': len(re.findall(r'Starting ingress review \d+ attempt=', launch)),
        'reviews_reopened_for_route_search': len(re.findall(
            r'Ingress review \d+ reopened for normal path verification', launch)),
        'finalized': regions(r'Terminated residual review=.*? area=(\d+\.\d+)'),
        'blocked_review_messages': blocked,
        'published_report_ids': report_ids(r'Verified floor report (\S+)'),
        'accepted_report_ids': report_ids(r'Accepted floor report (\S+)'),
        'handoff_ids': report_ids(r'Closed floor .*? as handoff (\S+)'),
        'verified_floor_heights': [float(height) for height in
                                   re.findall(r'Verified new floor at z=([-\d.]+)', launch)],
        'explorer_floor_sessions': report_ids(r'Explorer running for floor (\S+)'),
        'final_raw_inventory': final_inventory,
    }
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('resume', 'dynamic'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--source-checkpoint', type=Path)
    parser.add_argument('--budget', type=float, default=270.)
    parser.add_argument('--probe', choices=('moving','before_motion','narrow','lidar_relay','observe'), default='moving')
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--gazebo-port', type=int, required=True)
    args = parser.parse_args()
    if (args.mode == 'resume') != bool(args.source_checkpoint):
        parser.error('resume requires one source checkpoint; dynamic uses a fresh directory')
    if not (1 <= args.domain <= 101 and 1024 <= args.gazebo_port <= 65535 and args.budget > 0.):
        parser.error('provide a valid isolated ROS domain, Gazebo port and wall budget')

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    workspace = Path(__file__).resolve().parents[1]
    world = workspace / 'worlds/research_two_floor.world'
    checkpoint = output / 'checkpoint'
    checkpoint.mkdir()
    if args.source_checkpoint:
        original, _ = load_checkpoint(args.source_checkpoint, world_fingerprint(world))
        shutil.copytree(original, checkpoint / original.name)
        (checkpoint / 'LATEST').write_text(original.name + '\n')
        load_checkpoint(checkpoint, world_fingerprint(world))
        (output / 'source-checkpoint.txt').write_text(str(original) + '\n')

    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
                      GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.gazebo_port}',
                      ROS_LOG_DIR=str(output / 'ros'))
    rclpy.init(args=[])
    node = rclpy.create_node('reachability_gazebo_observer')
    log = output / 'launch.log'
    command = ['ros2', 'launch', 'go2_multifloor_exploration', 'full_multifloor_demo.launch.py',
               f'world:={world}', f'checkpoint_dir:={checkpoint}',
               f'resume:={"true" if args.mode == "resume" else "false"}',
               'gazebo_gui:=false', 'navigation_rviz:=false', 'mapping_rviz:=false',
               'record_trial:=false',
               f'start_exploration:={"false" if args.probe == "narrow" else "true"}']
    with (output / 'events.jsonl').open('w', buffering=1) as events, log.open('w') as launch_log:
        trial = Trial(node, events, args.mode, args.probe)
        launch = subprocess.Popen(command, cwd=workspace, stdout=launch_log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        started = time.monotonic()
        next_sample = started
        finished_probe = None
        reason = 'wall_budget'
        try:
            while time.monotonic() - started < args.budget:
                if launch.poll() is not None:
                    reason = 'launch_exited'
                    break
                rclpy.spin_once(node, timeout_sec=.05)
                if time.monotonic() >= next_sample:
                    trial.event('sample')
                    trial.update_probe(launch, log)
                    next_sample = time.monotonic() + .25
                if trial.bad_localization >= 5:
                    reason = 'localization_diverged'
                    break
                if (args.probe == 'narrow' and trial.phase in ('wait_for_motion', 'fixture_failed')
                        and any(status >= GoalStatus.STATUS_SUCCEEDED for status in trial.results.values())):
                    reason = 'narrow_goal_ended_before_obstacle'
                    break
                if trial.phase == 'done' and trial.sim is not None:
                    finished_probe = trial.sim if finished_probe is None else finished_probe
                    if trial.sim - finished_probe > 12.:
                        reason = 'dynamic_probes_finished'
                        break
        finally:
            trial.continue_publisher()
            trial.event('stop', reason=reason, phase=trial.phase)
            (output / 'stop-reason').write_text(reason + '\n')
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=18)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
                    try:
                        launch.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(launch.pid, signal.SIGKILL)
                        launch.wait()
    node.destroy_node()
    rclpy.shutdown()
    summarize_trial(output)


if __name__ == '__main__':
    main()
