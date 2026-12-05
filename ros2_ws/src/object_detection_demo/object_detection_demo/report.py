import csv
import math
from bisect import bisect_right
from dataclasses import dataclass, field
from itertools import groupby, zip_longest


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def yaw(pose):
    q = pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def planar_pose(pose):
    q = pose.orientation
    if not all(map(math.isfinite, (pose.position.x, pose.position.y, q.x, q.y, q.z, q.w))):
        return None
    theta = yaw(pose)
    return (pose.position.x, pose.position.y, theta) if math.isfinite(theta) else None


@dataclass
class Capture:
    robot_poses: list = field(default_factory=list)
    detections: list = field(default_factory=list)
    tracks: list = field(default_factory=list)

    def counts(self):
        return len(self.robot_poses), len(self.detections), len(self.tracks)

    def validate(self, pose_count, batch_count):
        expected = (pose_count, batch_count, batch_count)
        if self.counts() != expected:
            raise ValueError(f'Expected {expected} poses/batches/updates, received {self.counts()}')
        for messages, frame in ((self.robot_poses, 'world'), (self.detections, 'base_link'),
                                (self.tracks, 'world')):
            previous = -1
            for message in messages:
                current = stamp_ns(message.header)
                if message.header.frame_id != frame or current < previous:
                    raise ValueError(f'Invalid frame or backward measurement time in {frame}: {current}')
                previous = current
        for index, (detection, snapshot) in enumerate(zip(self.detections, self.tracks)):
            if snapshot.header.stamp != detection.header.stamp:
                raise ValueError(f'Detection and track timestamps differ at batch {index}')
            ids = {track.station_id for track in snapshot.tracks}
            if len(ids) != len(snapshot.tracks):
                raise ValueError(f'Duplicate station ID at batch {index}')
            for track in snapshot.tracks:
                pose = track.pose
                q = pose.orientation
                if not (math.isfinite(pose.position.x) and math.isfinite(pose.position.y)
                        and pose.position.z == 0.0 and q.x == q.y == 0.0
                        and abs(math.hypot(q.z, q.w) - 1.0) <= 1e-12):
                    raise ValueError(f'Invalid planar pose for station {track.station_id} at batch {index}')


def verify_reference(snapshots, reference, *, compare_heading=True):
    with reference.open(newline='') as source:
        reader = csv.DictReader(source)
        if reader.fieldnames != ['batch', 'stamp_ns', 'station_id', 'x', 'y', 'yaw']:
            raise ValueError(f'Invalid reference header in {reference}')
        batches = groupby(reader, lambda row: int(row['batch']))
        for index, (snapshot, group) in enumerate(zip_longest(snapshots, batches)):
            if snapshot is None or group is None or group[0] != index:
                raise ValueError(f'Reference and published batch sequences differ at batch {index}')
            expected = {}
            rows = list(group[1])
            for row in rows:
                if int(row['stamp_ns']) != stamp_ns(snapshot.header):
                    raise ValueError(f'Reference timestamp mismatch at batch {index}')
                if not row['station_id']:
                    if len(rows) != 1 or any(row[field] for field in ('x', 'y', 'yaw')):
                        raise ValueError(f'Invalid empty reference at batch {index}')
                    continue
                station_id = int(row['station_id'])
                if station_id in expected:
                    raise ValueError(f'Duplicate reference station {station_id} at batch {index}')
                expected[station_id] = [float(row[field]) for field in ('x', 'y', 'yaw')]
            if {track.station_id for track in snapshot.tracks} != expected.keys():
                raise ValueError(f'Station ID mismatch at batch {index}')
            for track in snapshot.tracks:
                x, y, theta = expected[track.station_id]
                dx = track.pose.position.x - x
                dy = track.pose.position.y - y
                dtheta = math.remainder(yaw(track.pose) - theta, math.tau)
                errors = (dx, dy, dtheta) if compare_heading else (dx, dy)
                if not all(abs(error) <= 1e-6 for error in errors):
                    raise ValueError(f'Pose mismatch at batch {index}, station {track.station_id}: '
                                     f'dx={dx:g}, dy={dy:g}, dyaw={dtheta:g}')


def world_detection_batches(capture):
    pose_times = [stamp_ns(message.header) for message in capture.robot_poses]
    for batch in capture.detections:
        index = bisect_right(pose_times, stamp_ns(batch.header)) - 1
        robot = planar_pose(capture.robot_poses[index].pose) if index >= 0 else None
        if robot is None:
            yield []
            continue
        x, y, theta = robot
        c, s = math.cos(theta), math.sin(theta)
        observations = []
        for detection in batch.poses:
            local = planar_pose(detection)
            if local is None:
                observations.append(None)
                continue
            dx, dy, angle = local
            world = (x + c * dx - s * dy, y + s * dx + c * dy, math.remainder(theta + angle, math.tau))
            observations.append(world if all(map(math.isfinite, world)) else None)
        yield observations
