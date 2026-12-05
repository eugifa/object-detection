import argparse
import math
import os
import signal
import subprocess
import sys
import time
from contextlib import ExitStack, suppress
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseArray, PoseStamped
from interfaces.msg import TrackArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosbag2_interfaces.srv import Resume
from std_srvs.srv import Trigger

from object_detection_demo.explorer import save_explorer
from object_detection_demo.report import Capture, verify_reference


def bag_layout(bag):
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    topics = {entry['topic_metadata']['name']: (entry['topic_metadata']['type'], entry['message_count'])
              for entry in metadata['topics_with_message_count']}
    for name, message_type in (('/robot_pose', 'geometry_msgs/msg/PoseStamped'),
                               ('/detections', 'geometry_msgs/msg/PoseArray')):
        if name not in topics or topics[name][0] != message_type:
            raise ValueError(f'Expected {name} with type {message_type} in {bag}')
    return topics['/robot_pose'][1], topics['/detections'][1], metadata['duration']['nanoseconds'] / 1e9


def stop_process(process):
    if process.poll() is not None:
        return
    with suppress(ProcessLookupError):
        os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def run(args):
    pose_count, batch_count, duration = bag_layout(args.bag)
    expected = (pose_count, batch_count, batch_count)
    capture = Capture()
    qos = QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tracker_exe = Path(get_package_prefix('station_tracker')) / 'lib/station_tracker/station_tracker'
    qos_path = Path(get_package_share_directory('object_detection_demo')) / 'config/player_qos.yaml'

    with ExitStack() as cleanup:
        rclpy.init(args=[])
        cleanup.callback(rclpy.try_shutdown)
        node = Node('station_replay')
        cleanup.callback(node.destroy_node)
        subscriptions = [
            node.create_subscription(PoseStamped, '/robot_pose', capture.robot_poses.append, qos),
            node.create_subscription(PoseArray, '/detections', capture.detections.append, qos),
            node.create_subscription(TrackArray, '/tracks', capture.tracks.append, qos),
        ]
        ready = node.create_client(Trigger, '/station_tracker/ready')
        resume = node.create_client(Resume, '/rosbag2_player/resume')
        tracker = subprocess.Popen([tracker_exe, '--ros-args', '-p',
                                    f'expected_pose_count:={pose_count}', '-p', 'transient_local:=true'],
                                   start_new_session=True)
        cleanup.callback(stop_process, tracker)
        player = subprocess.Popen(
            ['ros2', 'bag', 'play', str(args.bag), '--rate', str(args.rate), '--start-paused',
             '--disable-keyboard-controls', '--qos-profile-overrides-path', str(qos_path),
             '--wait-for-all-acked', '15000'], start_new_session=True)
        cleanup.callback(stop_process, player)

        def wait_until(predicate, label, deadline, allow_player_exit=False):
            while not predicate():
                if not rclpy.ok():
                    raise RuntimeError('ROS context stopped during replay')
                if tracker.poll() is not None:
                    raise RuntimeError(f'Tracker exited during {label} (status {tracker.returncode})')
                status = player.poll()
                if status is not None and (status != 0 or not allow_player_exit):
                    raise RuntimeError(f'Bag player exited during {label} (status {status})')
                if time.monotonic() > deadline:
                    raise RuntimeError(f'Timed out during {label}: received {capture.counts()}, expected {expected}')
                rclpy.spin_once(node, timeout_sec=0.1)

        startup_deadline = time.monotonic() + 45
        wait_until(lambda: ready.service_is_ready() and resume.service_is_ready()
                   and all(sub.get_publisher_count() == 1 for sub in subscriptions),
                   'topic discovery', startup_deadline)
        while True:
            future = ready.call_async(Trigger.Request())
            wait_until(future.done, 'tracker discovery', startup_deadline)
            if future.result().success:
                break
            if time.monotonic() >= startup_deadline:
                raise RuntimeError('Timed out waiting for the tracker to match all topics')
            rclpy.spin_once(node, timeout_sec=0.1)
        future = resume.call_async(Resume.Request())
        wait_until(future.done, 'resuming playback', startup_deadline, allow_player_exit=True)
        future.result()

        def completed():
            counts = capture.counts()
            if any(observed > total for observed, total in zip(counts, expected)):
                raise ValueError(f'Extra replay messages: received {counts}, expected {expected}')
            return player.poll() == 0 and counts == expected

        wait_until(completed, 'playback and final track delivery',
                   time.monotonic() + duration / args.rate + 45, allow_player_exit=True)

    capture.validate(pose_count, batch_count)
    reference = args.reference or args.position_reference
    if reference:
        verify_reference(capture.tracks, reference, compare_heading=args.reference is not None)
        fields = 'IDs and poses' if args.reference else 'IDs and positions'
        print(f'All {batch_count} update timestamps, {fields} match {reference}.', flush=True)
    explorer = args.output / 'station-replay.html'
    save_explorer(capture, explorer)
    print(f'Received {pose_count} poses, {batch_count} batches and {len(capture.tracks)} track updates. '
          f'Interactive replay: {explorer}', flush=True)


def main():
    parser = argparse.ArgumentParser(description='Replay a typed ROS 2 bag and save the interactive station viewer.')
    parser.add_argument('--bag', type=Path, default=Path('/data/stations'))
    parser.add_argument('--output', type=Path, default=Path('/artifacts'))
    parser.add_argument('--rate', type=float, default=1.0)
    references = parser.add_mutually_exclusive_group()
    references.add_argument('--reference', type=Path, help='Compare timestamps, IDs, positions and yaw.')
    references.add_argument('--position-reference', type=Path, help='Compare timestamps, IDs and positions.')
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error('--rate must be finite and positive')
    try:
        run(args)
    except (OSError, RuntimeError, ValueError) as error:
        print(f'Replay failed: {error}', file=sys.stderr)
        return 1
    return 0
