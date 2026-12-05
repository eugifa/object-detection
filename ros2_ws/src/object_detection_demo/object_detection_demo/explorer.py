import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory

from object_detection_demo.report import planar_pose, stamp_ns, world_detection_batches, yaw
from object_detection_demo.uncertainty import position_ellipse


def replay_data(capture):
    start = min((stamp_ns(stream[0].header) for stream in (capture.robot_poses, capture.tracks)
                 if stream), default=0)

    def relative_time(message):
        return (stamp_ns(message.header) - start) / 1e9

    def coordinates(x, y, theta):
        return [round(x, 6), round(y, 6), round(math.degrees(theta), 6)]

    def pose_values(pose):
        return coordinates(pose.position.x, pose.position.y, yaw(pose))

    robot = [[relative_time(msg), *coordinates(*p)] for msg in capture.robot_poses
             if (p := planar_pose(msg.pose)) is not None]
    frames = []
    for snapshot, raw in zip(capture.tracks, world_detection_batches(capture), strict=True):
        published = []
        for track in snapshot.tracks:
            ellipse = position_ellipse(track.position_covariance)
            match = track.detection_index if track.detection_index >= 0 else None
            published.append(dict(id=track.station_id, pose=pose_values(track.pose), raw=match,
                                  ellipse=ellipse._asdict()))
        readings = [coordinates(*obs) if obs is not None else None for obs in raw]
        frames.append(dict(t=relative_time(snapshot), raw=readings, tracks=published))
    return dict(robot=robot, frames=frames)


def save_explorer(capture, destination):
    template = Path(get_package_share_directory('object_detection_demo')) / 'viewer/replay.html'
    data = json.dumps(replay_data(capture), separators=(',', ':'), allow_nan=False)
    destination.parent.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=destination.parent) as staging:
        page = Path(staging) / destination.name
        page.write_text(template.read_text().replace('REPLAY_DATA_HERE', data))
        page.replace(destination)
