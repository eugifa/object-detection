import math

import pytest
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from interfaces.msg import Track, TrackArray

from object_detection_demo.report import Capture, verify_reference, world_detection_batches
from object_detection_demo.uncertainty import position_ellipse


def test_world_detections_use_last_eligible_pose():
    before = PoseArray()
    before.header.stamp.sec = 1
    point = Pose()
    point.position.x = 2.0
    before.poses.append(point)

    robot = PoseStamped()
    robot.header.stamp.sec = 2
    robot.pose.position.x = 10.0
    robot.pose.orientation.z = math.sin(math.pi / 4)
    robot.pose.orientation.w = math.cos(math.pi / 4)

    same_time = PoseArray()
    same_time.header.stamp.sec = 2
    same_time.poses.append(point)
    capture = Capture(robot_poses=[robot], detections=[before, same_time])
    points = list(world_detection_batches(capture))
    assert points[0] == []
    assert points[1][0] == pytest.approx((10.0, 2.0, math.pi / 2))


def test_reference_checks_frames_sharing_timestamp(tmp_path):
    header = 'batch,stamp_ns,station_id,x,y,yaw\n'
    filename = tmp_path / 'reference.csv'
    filename.write_text(header + '0,0,,,,\n1,0,3,2,0,6.283185307179586\n')
    first = TrackArray()
    second = TrackArray()
    track = Track()
    track.station_id = 3
    track.pose.position.x = 2.0
    track.pose.orientation.w = -1.0
    second.tracks.append(track)
    verify_reference([first, second], filename)
    track.pose.orientation.z, track.pose.orientation.w = 1.0, 0.0
    with pytest.raises(ValueError, match='Pose mismatch'):
        verify_reference([first, second], filename)
    verify_reference([first, second], filename, compare_heading=False)

    with pytest.raises(ValueError, match='ID mismatch'):
        verify_reference([second, first], filename)
    track.pose.position.x += 2e-6
    with pytest.raises(ValueError, match='Pose mismatch'):
        verify_reference([first, second], filename, compare_heading=False)


def test_two_sigma_ellipse_uses_world_principal_axes():
    ellipse = position_ellipse([0.005, -0.003, -0.003, 0.005])
    assert ellipse == pytest.approx((2 * math.sqrt(0.008), 2 * math.sqrt(0.002), -math.pi / 4))
    assert position_ellipse([0.0, 0.0, 0.0, 0.01]) == pytest.approx((0.2, 0.0, math.pi / 2))
    assert position_ellipse([0.0] * 4) == (0.0, 0.0, 0.0)
