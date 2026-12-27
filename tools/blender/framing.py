"""Where the two cameras look. Nothing here needs Blender.

Both are orthographic, have the same scale and never turn, so a metre and a direction look
the same in both images. While the vehicles are close, both look at the midpoint between
them. Farther apart, each camera stays near its own vehicle.
"""

import math

# One half of a 1920x1080 image.
PANEL = (960, 1080)
# The height of the image in metres, square to the view. The width is 7.82 m.
SCALE = 8.8
# From straight down, about the world's x axis: the camera is south of what it looks at.
TILT = 0.40
# No part of a vehicle or its ring gets closer to a border than this part of the image.
INSET = 0.05

# How far a vehicle may be from the middle of its image, in metres. Up to the first
# distance the camera looks at the midpoint. From there on it falls behind smoothly and
# never reaches the second one.
SHARED = 1.8
FARTHEST = 2.5


def target(own, other):
    """The point on the ground that the camera of the vehicle at `own` looks at.

    It moves at most as far as the vehicle and the midpoint together, which is never more
    than twice as far as the faster one of the vehicles.
    """
    to_middle = ((other[0] - own[0]) / 2, (other[1] - own[1]) / 2)
    distance = math.hypot(*to_middle)
    if distance <= SHARED:
        share = 1.0
    else:
        slack = FARTHEST - SHARED
        share = (SHARED + slack * math.tanh((distance - SHARED) / slack)) / distance
    return own[0] + share * to_middle[0], own[1] + share * to_middle[1]


def targets(replay, frame):
    a, b = (run.pose(frame)[:2] for run in replay.runs)
    return target(a, b), target(b, a)


def project(point, looking_at):
    """Where a point (x, y, z) is in the image, as parts of its width and its height.

    (0, 0) is the lower left corner and (1, 1) the upper right one.
    """
    x, y = point[0] - looking_at[0], point[1] - looking_at[1]
    up = y * math.cos(TILT) + point[2] * math.sin(TILT)
    return 0.5 + x / (SCALE * PANEL[0] / PANEL[1]), 0.5 + up / SCALE
