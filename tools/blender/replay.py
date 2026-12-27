"""Reads the JSON that `examples/export` prints and says what each frame shows.

`docs/export-format.md` describes the document. Only the fields that the drawing uses are
checked, and unknown ones are ignored. Nothing here needs Blender.
"""

import hashlib
import json
import math
from typing import NamedTuple

FPS = 50
FRAME_MS = 1000 // FPS

DRIVE_TYPES = {"fixed_speed": "fixed speed", "changing_speed": "changing speed"}
OUTCOMES = ("finish", "exit", "timeout")
# What version 1 of the format documents. The vehicle and the framing are built for them.
DISK_RADIUS = 0.9
ROAD_WIDTH = 4.0
TIMEOUT_MS = 15_000
MAX_ROAD_SPACING = 0.1

# Blender stores single precision. Within these bounds it is exact to about 0.01 mm and
# 0.004 mrad, and every course lies well within them.
MAX_COORDINATE = 250.0
MAX_HEADING = 100.0
# The document rounds nothing, so parts that describe the same point agree much closer.
SAME_PLACE = 1e-6


class BadReplay(ValueError):
    """The document cannot be drawn. The message says where and why."""


class Pose(NamedTuple):
    x: float
    y: float
    heading: float


class Event(NamedTuple):
    name: str
    time_ms: int

    @property
    def frame(self):
        """The first frame at or after the event."""
        return frame_at_or_after(self.time_ms)

    @property
    def label(self):
        return f"{self.name} {self.time_ms} ms"


class Gate(NamedTuple):
    kind: str
    number: int | None
    left: tuple[float, float]
    right: tuple[float, float]


class Road(NamedTuple):
    closed: bool
    length: float
    distance: list[float]
    center: list[tuple[float, float]]
    left: list[tuple[float, float]]
    right: list[tuple[float, float]]
    gates: list[Gate]


class Run(NamedTuple):
    type: str
    delay_ms: int
    outcome: str
    elapsed_ms: int
    checkpoints: list[Event]
    x: list[float]
    y: list[float]
    heading: list[float]

    def pose(self, frame):
        """The recorded sample that a frame shows. After the end it is the last one."""
        index = min(FRAME_MS * (frame - 1), self.elapsed_ms)
        return Pose(self.x[index], self.y[index], self.heading[index])

    @property
    def events(self):
        return [*self.checkpoints, Event(self.outcome, self.elapsed_ms)]


class Replay(NamedTuple):
    road: Road
    disk_radius: float
    runs: list[Run]
    # Of the bytes that the document was read from, to tell it from every other one.
    sha256: str

    @property
    def last_frame(self):
        """The first frame at which both drives have ended."""
        return frame_at_or_after(max(run.elapsed_ms for run in self.runs))


def frame_at_or_after(time_ms):
    return 1 + -(-time_ms // FRAME_MS)


def read(path):
    with open(path, "rb") as file:
        return parse(file.read())


def decode(data):
    """The fields of a document, given as bytes. Their values are not checked yet."""
    try:
        # Takes the NaN and Infinity that Python would accept as the errors they are.
        document = json.loads(data, parse_constant=_not_json)
    except RecursionError:
        raise BadReplay("not a UnitLap export: nested too deeply") from None
    except ValueError as error:
        raise BadReplay(f"not valid JSON: {error}") from None
    return _Field(document, "document")


def parse(data):
    """Checks a document, given as bytes, and returns what is needed to draw it."""
    root = decode(data)
    if root["schema"].value != "unitlap-export":
        root["schema"].fail('is not "unitlap-export"')
    root["schema_version"].must_be(1)
    root["sample_period_ms"].must_be(1)
    root["control_period_ms"].must_be(10)
    radius = root["vehicle"]["disk_radius"]
    if radius.number() != DISK_RADIUS:
        radius.fail(f"is not {DISK_RADIUS}, the radius that version 1 documents")
    road = _road(root["track"])
    checkpoints = sum(gate.kind == "checkpoint" for gate in road.gates)
    runs = root["runs"].items()
    if len(runs) != 2:
        root["runs"].fail(f"has {len(runs)} drives and not 2")
    drives = [_run(run, checkpoints) for run in runs]
    return Replay(road, radius.number(), drives, hashlib.sha256(data).hexdigest())


def _not_json(name):
    raise ValueError(f"{name} is not a JSON number")


class _Field:
    """A value of the document and where it is, for the messages."""

    def __init__(self, value, path):
        self.value = value
        self.path = path

    def fail(self, problem):
        raise BadReplay(f"{self.path} {problem}")

    def __getitem__(self, name):
        if not isinstance(self.value, dict):
            self.fail("is not an object")
        path = name if self.path == "document" else f"{self.path}.{name}"
        if name not in self.value:
            raise BadReplay(f"{path} is missing")
        return _Field(self.value[name], path)

    def items(self):
        if not isinstance(self.value, list):
            self.fail("is not a list")
        return [_Field(item, f"{self.path}[{i}]") for i, item in enumerate(self.value)]

    def integer(self, low, high):
        if type(self.value) is not int:
            self.fail("is not an integer")
        if not low <= self.value <= high:
            self.fail(f"is not from {low} to {high}")
        return self.value

    def must_be(self, expected):
        if type(self.value) is not int or self.value != expected:
            self.fail(f"is not {expected}, the only value this renderer supports")

    def boolean(self):
        if type(self.value) is not bool:
            self.fail("is not true or false")
        return self.value

    def one_of(self, names):
        if not isinstance(self.value, str) or self.value not in names:
            self.fail(f"is not one of {', '.join(names)}")
        return self.value

    def number(self, limit=math.inf):
        if type(self.value) not in (int, float):
            self.fail("is not a number")
        try:
            number = float(self.value)
        except OverflowError:
            number = math.inf
        if not math.isfinite(number):
            self.fail("is not a finite number")
        if abs(number) > limit:
            self.fail(f"is beyond {limit:g}, which is too far to be drawn exactly")
        return number

    def column(self, limit, length=None):
        items = self.items()
        if length is not None and len(items) != length:
            self.fail(f"has {len(items)} entries and not {length}")
        return [item.number(limit) for item in items]

    def point(self):
        return tuple(self.column(MAX_COORDINATE, 2))


def _road(track):
    closed = track["closed"].boolean()
    if track["road_width"].number() != ROAD_WIDTH:
        track["road_width"].fail(f"is not {ROAD_WIDTH}, the width that version 1 documents")
    road = track["road"]
    distance = road["distance"].column(math.inf)
    count = len(distance)
    if count < 2:
        road["distance"].fail("has fewer than 2 entries")

    def points(x, y):
        columns = (road[name].column(MAX_COORDINATE, count) for name in (x, y))
        return list(zip(*columns))

    center = points("x", "y")
    left, right = points("left_x", "left_y"), points("right_x", "right_y")
    heading = road["heading"].column(MAX_HEADING, count)
    length = track["length"].number()
    if distance[0] != 0.0 or not _close(distance[-1], length):
        road["distance"].fail("does not go from 0 to the length of the track")
    for i, place in enumerate(zip(center, heading)):
        if not _is_across(left[i], right[i], *place):
            road.fail(f"has edges at entry {i} that do not match its center and heading")
        if i == 0:
            continue
        step = distance[i] - distance[i - 1]
        if not 0.0 < step <= MAX_ROAD_SPACING + SAME_PLACE:
            road["distance"].fail(f"does not go on by at most 0.1 m at entry {i}")
        # A chord is shorter than its arc, but at this spacing by far less than 1%.
        if not 0.99 * step - SAME_PLACE <= math.dist(*center[i - 1 : i + 1]) <= step + SAME_PLACE:
            road.fail(f"has a gap or a jump at entry {i}")
    if closed and not (_same(center[0], center[-1]) and _same(left[0], left[-1])):
        road.fail("does not end where it starts, although the track is closed")
    gates = _gates(track["gates"], closed, distance, center)
    return Road(closed, length, distance, center, left, right, gates)


def _gates(field, closed, distance, center):
    items = field.items()
    if len(items) < 2:
        field.fail("does not have a start and a finish")
    if len(items) > 2 and not closed:
        field.fail("has checkpoints, although the track is open")
    gates = []
    before = -math.inf
    for i, item in enumerate(items):
        kind = "start" if i == 0 else "finish" if i == len(items) - 1 else "checkpoint"
        if item["kind"].value != kind:
            item["kind"].fail(f'is not "{kind}"')
        number = item["number"]
        if kind == "checkpoint":
            number.must_be(i)
        elif number.value is not None:
            number.fail("is not null")
        at = item["distance"].number()
        if not before < at:
            item["distance"].fail("is not after the gate before it")
        before = at
        place = tuple(item[name].number(MAX_COORDINATE) for name in ("x", "y"))
        left, right = item["left"].point(), item["right"].point()
        if not _is_across(left, right, place, item["heading"].number(MAX_HEADING)):
            item.fail("has ends that do not match its center and heading")
        # It is between two points of the road, so it is near both of them.
        nearest = min(range(len(distance)), key=lambda j: abs(distance[j] - at))
        apart = abs(distance[nearest] - at)
        ends = kind != "checkpoint" and nearest != (0 if kind == "start" else len(center) - 1)
        if (
            ends
            or apart > MAX_ROAD_SPACING
            or math.dist(place, center[nearest]) > apart + SAME_PLACE
        ):
            item.fail("is not on the road at its distance")
        gates.append(Gate(kind, number.value, left, right))
    return gates


def _run(field, checkpoint_count):
    outcome = field["outcome"].one_of(OUTCOMES)
    elapsed_ms = field["elapsed_ms"].integer(1, TIMEOUT_MS)
    if outcome == "timeout" and elapsed_ms != TIMEOUT_MS:
        field["elapsed_ms"].fail(f"is not {TIMEOUT_MS}, although the drive is a timeout")
    checkpoints = []
    for number, item in enumerate(field["checkpoints"].items(), 1):
        if number > checkpoint_count:
            item.fail("is a checkpoint that the track does not have")
        item["number"].must_be(number)
        earliest = checkpoints[-1].time_ms + 1 if checkpoints else 1
        time_ms = item["time_ms"].integer(earliest, elapsed_ms)
        checkpoints.append(Event(f"checkpoint {number}", time_ms))
    if outcome == "finish" and len(checkpoints) != checkpoint_count:
        field["checkpoints"].fail("does not have every checkpoint, although the drive finished")
    samples = field["samples"]
    count = elapsed_ms + 1
    return Run(
        type=DRIVE_TYPES[field["type"].one_of(DRIVE_TYPES)],
        delay_ms=field["delay_ms"].integer(0, TIMEOUT_MS),
        outcome=outcome,
        elapsed_ms=elapsed_ms,
        checkpoints=checkpoints,
        x=samples["x"].column(MAX_COORDINATE, count),
        y=samples["y"].column(MAX_COORDINATE, count),
        heading=samples["heading"].column(MAX_HEADING, count),
    )


def _is_across(left, right, center, heading):
    """Whether two points are the road edges beside a center, seen in its direction."""
    x, y = -math.sin(heading) * ROAD_WIDTH / 2, math.cos(heading) * ROAD_WIDTH / 2
    return _same(left, (center[0] + x, center[1] + y)) and _same(
        right, (center[0] - x, center[1] - y)
    )


def _same(a, b):
    return math.dist(a, b) <= SAME_PLACE


def _close(a, b):
    return abs(a - b) <= SAME_PLACE
