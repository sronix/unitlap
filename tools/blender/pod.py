"""The shape of the racing pods, in metres. Nothing here needs Blender.

The nose points along +x, +y is to the left and z = 0 is the road. The scoring disk of the
model is what counts, so everything stays within it and low enough towards the ends that
the ring around the disk is never hidden from the cameras.
"""

import math

from road import Mesh, strip_faces

LENGTH = 1.52
MIDDLE = 0.02  # of the length, seen from the center of the disk
BASE = 0.045

# Half the width of the body along x: full at the wheels and narrow at the cockpit.
WIDTHS = [
    (-0.8, 0.40),
    (-0.6, 0.465),
    (-0.42, 0.495),
    (-0.2, 0.44),
    (0.0, 0.385),
    (0.18, 0.42),
    (0.4, 0.485),
    (0.58, 0.46),
    (0.85, 0.36),
]
# The height of the spine under the canopy.
SPINE = [
    (-0.8, 0.13),
    (-0.6, 0.19),
    (-0.35, 0.265),
    (-0.1, 0.30),
    (0.12, 0.29),
    (0.32, 0.225),
    (0.55, 0.155),
    (0.85, 0.09),
]
# And of the lower deck between the spine and the wheel arches.
DECK = [
    (-0.8, 0.13),
    (-0.5, 0.17),
    (-0.2, 0.175),
    (0.05, 0.165),
    (0.3, 0.15),
    (0.55, 0.125),
    (0.85, 0.09),
]
# Center, reach along and across, and height of the arch over a front and a rear wheel.
ARCHES = [(0.44, 0.335, 0.30, 0.165, 0.265), (-0.43, 0.345, 0.33, 0.165, 0.295)]


def curve(knots, x):
    """A smooth line through the knots, level beyond the ends (Catmull-Rom)."""
    if x <= knots[0][0]:
        return knots[0][1]
    if x >= knots[-1][0]:
        return knots[-1][1]
    i = next(i for i in range(len(knots) - 1) if x <= knots[i + 1][0])

    def slope(j):
        a, b = knots[max(j - 1, 0)], knots[min(j + 1, len(knots) - 1)]
        return (b[1] - a[1]) / (b[0] - a[0])

    (x0, y0), (x1, y1) = knots[i : i + 2]
    h = x1 - x0
    t = (x - x0) / h
    return (
        y0 * (1 + 2 * t) * (1 - t) ** 2
        + slope(i) * h * t * (1 - t) ** 2
        + y1 * t * t * (3 - 2 * t)
        + slope(i + 1) * h * t * t * (t - 1)
    )


def half_width(x):
    t = min(abs(x - MIDDLE) / (LENGTH / 2), 1.0)
    return curve(WIDTHS, x) * (1 - t**4) ** (1 / 3.2)


def _bump(t):
    return (1 - t * t) ** 2 if abs(t) < 1 else 0.0


def _blend(a, b, softness=0.035):
    """The higher one of two heights, with a rounded transition."""
    h = max(softness - abs(a - b), 0.0) / softness
    return max(a, b) + h * h * softness / 4


def top(x, y):
    """The height of the body without its rounded sides."""
    deck = curve(DECK, x)
    height = deck + (curve(SPINE, x) - deck) * _bump(y / 0.30)
    for center_x, center_y, reach_x, reach_y, arch in ARCHES:
        across = (abs(y) - center_y) / reach_y
        # The outside of an arch goes straight on into the side of the body.
        side = _bump(across) if across < 0 else 1.0
        along = (x - center_x) / reach_x
        height = _blend(height, 0.06 + (arch - 0.06) * _bump(along * 0.8) * side)
    return height


def body(x, y):
    """The height of the painted surface, or None beside the body."""
    width = half_width(x)
    if width <= 0 or abs(y) >= width:
        return None
    side = (1 - (abs(y) / width) ** 5) ** (1 / 2.4)
    return BASE + (top(x, y) - BASE) * side


def canopy_half_width(x):
    t = (x - 0.02) / 0.36
    # Blunt in front and drawn out to the back.
    t = t if t > 0 else t * 0.80
    return 0.185 * max(1 - abs(t) ** 2.3, 0.0) ** 0.62


def canopy(x, y):
    width = canopy_half_width(x)
    if width <= 0 or abs(y) >= width:
        return None
    roof = 0.455 - 0.42 * (x + 0.04) ** 2 - (0.9 * max(x - 0.05, 0.0) ** 2)
    base = curve(SPINE, x) - 0.05
    return base + (roof - base) * (1 - (abs(y) / width) ** 2.2) ** 0.55 * _rise(x)


def _rise(x):
    t = (x - 0.02) / 0.36
    t = t if t > 0 else t * 0.80
    return max(1 - abs(t) ** 3.0, 0.0) ** 0.5


def _spread(n):
    """Numbers from -1 to 1 that are dense at both ends, for round borders."""
    return [-math.cos(math.pi * i / n) for i in range(n + 1)]


def shell(height, width, front, back, rows, columns, base):
    """A closed surface over a plan that is symmetric to x."""
    middle, half = (front + back) / 2, (front - back) / 2
    points = []
    for along in _spread(rows):
        x = middle + half * along
        w = width(x)
        for across in _spread(columns):
            y = -w * across
            z = height(x, y) if w > 0 else None
            points.append((x, y, base(x) if z is None else z))
    return Mesh(points, strip_faces(rows + 1, columns + 1))


def body_shell():
    front, back = MIDDLE + LENGTH / 2, MIDDLE - LENGTH / 2
    return shell(body, half_width, front, back, 150, 88, lambda x: BASE)


def canopy_shell():
    return shell(canopy, canopy_half_width, 0.38, -0.43, 64, 40, lambda x: curve(SPINE, x) - 0.05)


def undertray():
    """A thin plate that shows a few centimetres around the body."""
    outline = []
    for along in _spread(60):
        x = MIDDLE + (LENGTH / 2 + 0.018) * along
        t = min(abs(along), 1.0)
        w = (curve(WIDTHS, x) + 0.022) * max(1 - t**7, 0.0) ** (1 / 3.2)
        # Within the ring, with a little room.
        outline.append((x, min(w, math.sqrt(max(0.852**2 - x * x, 0.0)))))
    return plate(
        [(x, -w) for x, w in outline] + [(x, w) for x, w in outline[-2:0:-1]], 0.022, 0.036
    )


def plate(outline, low, high):
    """A flat piece between two heights. The outline runs counterclockwise."""
    n = len(outline)
    points = [(*p, low) for p in outline] + [(*p, high) for p in outline]
    sides = [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    return Mesh(points, [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n)), *sides])


def patch(corners, lift=0.0025, height=body, steps=14):
    """A thin piece that follows the painted surface, over a quadrilateral seen from above.

    The corners run counterclockwise.
    """
    (a, b, c, d) = corners
    points = []
    for i in range(steps + 1):
        for j in range(steps + 1):
            u, v = i / steps, j / steps
            x, y = (
                (1 - u) * ((1 - v) * a[k] + v * b[k]) + u * ((1 - v) * d[k] + v * c[k])
                for k in (0, 1)
            )
            points.append(_lifted(x, y, height, lift))
    return Mesh(points, strip_faces(steps + 1, steps + 1))


def line(path, width=0.006, lift=0.0015, height=body):
    """A narrow piece along a path of (x, y) points on the painted surface."""
    path = [
        (a[0] + (b[0] - a[0]) * i / 12, a[1] + (b[1] - a[1]) * i / 12)
        for a, b in zip(path, path[1:])
        for i in range(12)
    ] + [path[-1]]
    points = []
    for i, (x, y) in enumerate(path):
        before, after = path[max(i - 1, 0)], path[min(i + 1, len(path) - 1)]
        dx, dy = after[0] - before[0], after[1] - before[1]
        scale = width / 2 / math.hypot(dx, dy)
        points += [
            _lifted(x - dy * scale, y + dx * scale, height, lift),
            _lifted(x + dy * scale, y - dx * scale, height, lift),
        ]
    return Mesh(points, strip_faces(len(path), 2))


def _lifted(x, y, height, lift):
    z = height(x, y)
    if z is None:
        raise ValueError(f"({x}, {y}) is beside the surface")
    step = 1e-4
    ahead, left = height(x + step, y), height(x, y + step)
    dx = (ahead - z) / step if ahead is not None else 0.0
    dy = (left - z) / step if left is not None else 0.0
    scale = lift / math.sqrt(1 + dx * dx + dy * dy)
    return x - dx * scale, y - dy * scale, z + scale


def mirrored(mesh):
    points = [(x, -y, z) for x, y, z in mesh.points]
    return Mesh(points, [face[::-1] for face in mesh.faces])


def joined(meshes):
    points, faces = [], []
    for mesh in meshes:
        faces += [tuple(i + len(points) for i in face) for face in mesh.faces]
        points += mesh.points
    return Mesh(points, faces)


WING_FRONT, WING_BACK, WING_HALF = -0.550, -0.685, 0.335
WING_Z = 0.232


def wing_height(x, y):
    """The upper side of the rear aerofoil."""
    t = (WING_FRONT - x) / (WING_FRONT - WING_BACK)
    if not -1e-9 <= t <= 1 + 1e-9:
        return None
    t = min(max(t, 0.0), 1.0)
    return WING_Z + 0.030 * math.sqrt(t) * (1 - t) + 0.016 * t


def wing():
    """A cambered section across the back."""
    rows = [i / 20 for i in range(21)]
    section = []
    for t in rows:
        x = WING_FRONT + (WING_BACK - WING_FRONT) * t
        section.append((x, wing_height(x, 0.0)))
    for t in rows[-2:0:-1]:
        x = WING_FRONT + (WING_BACK - WING_FRONT) * t
        section.append((x, WING_Z - 0.012 * math.sqrt(t) * (1 - t) + 0.014 * t))
    n = len(section)
    points = [(x, y, z) for y in (-WING_HALF, WING_HALF) for x, z in section]
    faces = [(i, i + n, (i + 1) % n + n, (i + 1) % n) for i in range(n)]
    return Mesh(points, faces + [tuple(range(n)), tuple(range(2 * n - 1, n - 1, -1))])


def upright(outline, y, thickness):
    """A flat vertical piece, from an outline of (x, z) points seen from its right side."""
    n = len(outline)
    points = [(x, y - thickness / 2, z) for x, z in outline]
    points += [(x, y + thickness / 2, z) for x, z in outline]
    sides = [(i + n, (i + 1) % n + n, (i + 1) % n, i) for i in range(n)]
    return Mesh(points, [tuple(range(n)), tuple(range(2 * n - 1, n - 1, -1)), *sides])


def wing_mounts():
    end = [(-0.550, 0.205), (-0.686, 0.205), (-0.686, 0.244), (-0.640, 0.258), (-0.565, 0.250)]
    post = [(-0.52, 0.15), (-0.62, 0.13), (-0.66, 0.236), (-0.60, 0.236)]
    pieces = [upright(end[::-1], side * WING_HALF, 0.010) for side in (-1, 1)]
    pieces += [upright(post[::-1], side * 0.13, 0.012) for side in (-1, 1)]
    return joined(pieces)


def fin():
    """The thin spine behind the cockpit."""
    outline = [
        (-0.16, 0.36),
        (-0.18, 0.425),
        (-0.30, 0.41),
        (-0.52, 0.335),
        (-0.56, 0.32),
        (-0.54, 0.17),
    ]
    return upright(outline, 0.0, 0.010)


def marks(count):
    """One or two bars across the aerofoil, and the same along the nose."""
    offsets = {1: [0.0], 2: [-0.05, 0.05]}[count]
    pieces = []
    for y in offsets:
        w = 0.030
        bar = [
            (WING_BACK + 0.004, y - w),
            (WING_FRONT - 0.006, y - w),
            (WING_FRONT - 0.006, y + w),
            (WING_BACK + 0.004, y + w),
        ]
        pieces.append(patch(bar, height=wing_height))
        w = 0.022
        pieces.append(
            patch([(0.40, y - w), (0.735, y - w), (0.735, y + w), (0.40, y + w)], steps=30)
        )
    return joined(pieces)


def _both(meshes):
    return joined([*meshes, *(mirrored(mesh) for mesh in meshes)])


def vents():
    pieces = []
    for i in range(4):  # over the front wheels
        x = 0.355 + 0.042 * i
        pieces.append(patch([(x, 0.285), (x + 0.020, 0.275), (x + 0.020, 0.375), (x, 0.385)]))
    for i in range(4):  # over the rear wheels
        x = -0.52 + 0.046 * i
        pieces.append(patch([(x, 0.295), (x + 0.022, 0.285), (x + 0.022, 0.385), (x, 0.395)]))
    for i in range(3):  # the outlets behind the front wheels
        x = 0.02 + 0.055 * i
        pieces.append(
            patch([(x - 0.05, 0.235), (x - 0.022, 0.235), (x + 0.02, 0.325), (x - 0.008, 0.325)])
        )
    # The inlets beside the nose.
    pieces.append(patch([(0.60, 0.075), (0.695, 0.070), (0.685, 0.185), (0.615, 0.195)]))
    return _both(pieces)


def seams():
    return _both(
        [
            line([(0.36, 0.02), (0.36, 0.18), (0.30, 0.24), (0.22, 0.375)]),
            line([(-0.22, 0.17), (-0.24, 0.26), (-0.20, 0.40)]),
            line([(-0.24, 0.26), (-0.56, 0.20)]),
        ]
    )


def _lamp(grow):
    g = grow
    return patch(
        [
            (0.555 - g, 0.265 - g),
            (0.665 + g, 0.235 - g),
            (0.640 + g, 0.330 + g),
            (0.560 - g, 0.375 + g),
        ],
        lift=0.002 if g else 0.004,
    )


def lamp_housings():
    return _both([_lamp(0.012)])


def lamps():
    """Two bright strips in each front light."""
    return _both(
        [
            patch([(0.625, 0.248), (0.655, 0.242), (0.634, 0.322), (0.608, 0.334)], lift=0.005),
            patch([(0.572, 0.268), (0.596, 0.262), (0.584, 0.345), (0.566, 0.358)], lift=0.005),
        ]
    )


def tail_lamps():
    return _both([patch([(-0.690, 0.120), (-0.672, 0.120), (-0.652, 0.270), (-0.670, 0.270)])])


def ring(outer, width=0.024, height=0.012, segments=256):
    """The border of the scoring disk, just above the road and its paint."""
    points = []
    for i in range(segments):
        turn = math.tau * i / segments
        points += [(r * math.cos(turn), r * math.sin(turn), height) for r in (outer, outer - width)]
    return Mesh(points, [face[::-1] for face in strip_faces(segments, 2, True)])


def chevron(radius, height=0.012):
    """A small arrowhead between the nose and the ring."""
    tip, reach, sweep, width = radius - 0.032, 0.17, 0.052, 0.022
    points = [
        (tip, 0.0),
        (tip - sweep, reach),
        (tip - sweep - width, reach),
        (tip - width, 0.0),
        (tip - sweep - width, -reach),
        (tip - sweep, -reach),
    ]
    return Mesh([(*p, height) for p in points], [(0, 1, 2, 3), (0, 3, 4, 5)])
