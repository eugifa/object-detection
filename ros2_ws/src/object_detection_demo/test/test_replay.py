import json
import os
import re
import subprocess
import time
from pathlib import Path

import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from interfaces.msg import TrackArray
from rclpy.serialization import serialize_message


def test_replay_duplicate_batches_and_final_pose(tmp_path):
    bag = tmp_path / 'stations'
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for i, (name, kind) in enumerate([('/robot_pose', 'PoseStamped'), ('/detections', 'PoseArray')]):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=i + 1, name=name, type='geometry_msgs/msg/' + kind, serialization_format='cdr'))

    def record(index, sec, nanosec, robot_x=None, observed_x=None, invalid_first=False):
        observation = Pose()
        observation.orientation.w = 1.0
        if robot_x is not None:
            topic = '/robot_pose'
            msg = PoseStamped()
            msg.header.frame_id = 'world'
            observation.position.x = robot_x
            msg.pose = observation
        else:
            topic = '/detections'
            msg = PoseArray()
            msg.header.frame_id = 'base_link'
            if invalid_first:
                invalid = Pose()
                invalid.position.x = observed_x
                invalid.orientation.z = float('nan')
                msg.poses.append(invalid)
            if observed_x is not None:
                observation.position.x = observed_x
                msg.poses.append(observation)
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nanosec
        writer.write(topic, serialize_message(msg), 10_000_000_000 + index * 10_000_000)

    record(0, 9, 900_000_000, observed_x=5.0)
    record(1, 10, 0, observed_x=1.0)
    record(2, 10, 0, robot_x=1.0)
    record(3, 10, 0, robot_x=2.0)
    record(4, 10, 0, observed_x=1.0, invalid_first=True)
    record(5, 10, 500_000_000, robot_x=2.0)
    record(6, 11, 200_000_000)
    record(7, 11, 300_000_000, observed_x=1.125)
    del writer

    reference = tmp_path / 'reference.csv'
    reference.write_text('batch,stamp_ns,station_id,x,y,yaw\n'
                         '0,9900000000,,,,\n1,10000000000,,,,\n'
                         '2,10000000000,0,3,0,0\n'
                         '3,11200000000,,,,\n4,11300000000,0,3.0416666667,0,0\n')
    output = tmp_path / 'artifacts'
    executable = Path(get_package_prefix('object_detection_demo')) / 'lib/object_detection_demo/replay'
    environment = dict(os.environ, ROS_DOMAIN_ID=str(os.getpid() % 90 + 1),
                       ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    subprocess.run([executable, '--bag', bag, '--output', output, '--reference', reference],
                   env=environment, check=True, timeout=100)
    assert {path.name for path in output.iterdir()} == {'station-replay.html'}
    viewer = (output / 'station-replay.html').read_text()
    data = json.loads(re.search(r'<script type="application/json" id="replay-data">(.*?)</script>', viewer)[1])
    assert len(data['robot']) == 3
    assert [frame['t'] for frame in data['frames']] == [0, 0.1, 0.1, 1.3, 1.4]
    assert [len(frame['tracks']) for frame in data['frames']] == [0, 0, 1, 0, 1]
    first = data['frames'][2]['tracks'][0]
    assert data['frames'][0]['raw'] == []
    assert data['frames'][2]['raw'] == [None, [3, 0, 0]]
    assert first == dict(id=0, pose=[3, 0, 0], raw=1, ellipse=dict(major=0, minor=0, angle=0))
    revisit = data['frames'][4]['tracks'][0]
    assert (revisit['id'], revisit['raw']) == (0, 0)


def test_launch_reports_a_failed_replay(tmp_path):
    result = subprocess.run(
        ['ros2', 'launch', 'object_detection_demo', 'replay.launch.py', f'bag:={tmp_path / "missing"}'],
        capture_output=True, text=True, timeout=30)
    assert 'metadata.yaml' in result.stdout + result.stderr
    assert result.returncode != 0


def test_finite_pose_count_accepts_volatile_publishers(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(os.getpid() % 90 + 1))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('volatile_sensor')
    executable = Path(get_package_prefix('station_tracker')) / 'lib/station_tracker/station_tracker'
    try:
        poses = node.create_publisher(PoseStamped, '/robot_pose', 10)
        detections = node.create_publisher(PoseArray, '/detections', 10)
        received = []
        tracks = node.create_subscription(TrackArray, '/tracks', received.append, 10)
        with subprocess.Popen([executable, '--ros-args', '-p', 'expected_pose_count:=1']) as tracker:
            try:
                deadline = time.monotonic() + 10
                while not (poses.get_subscription_count() and detections.get_subscription_count()
                           and tracks.get_publisher_count()):
                    assert tracker.poll() is None
                    assert time.monotonic() < deadline, 'Volatile sensor publishers did not match the tracker'
                    rclpy.spin_once(node, timeout_sec=0.1)
                robot = PoseStamped()
                robot.header.frame_id = 'world'
                batch = PoseArray()
                batch.header.frame_id = 'base_link'
                batch.header.stamp.sec = 1
                poses.publish(robot)
                detections.publish(batch)
                while not received:
                    assert tracker.poll() is None
                    assert time.monotonic() < deadline, 'No track update for the final batch'
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert received[0].header.stamp == batch.header.stamp
                assert received[0].header.frame_id == 'world'
            finally:
                tracker.terminate()
    finally:
        node.destroy_node()
        rclpy.shutdown()
