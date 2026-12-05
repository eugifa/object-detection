import math
from typing import NamedTuple


class PositionEllipse(NamedTuple):
    major: float  # Two-standard-deviation semiaxes, in metres.
    minor: float
    angle: float  # Counterclockwise from world +x, in radians.


def position_ellipse(covariance):
    xx, xy, _, yy = covariance
    difference = math.hypot(xx - yy, 2 * xy)
    major = 2 * math.sqrt((xx + yy + difference) / 2)
    minor = 2 * math.sqrt(max(0, (xx + yy - difference) / 2))
    return PositionEllipse(major, minor, 0.5 * math.atan2(2 * xy, xx - yy))
