"""What the broadcast says about two drives, all of it from the recorded values.

`replay.py` checks everything that the renderer needs too. This adds the speeds, the
requests and the clearance, and works out splits, results and the steering example.
Times are whole milliseconds. Nothing here needs another package.
"""

import math
from typing import NamedTuple

import replay as replays

TRACKS = ("left corner", "right corner", "S-bend", "oval", "chicane")
TICK_MS = 10
MAX_DELAY_MS = 200
# What version 1 of the format documents.
MAX_SPEED = 20.0
MAX_CURVATURE = 0.25
# Automatic choice of the steering example: less than this is as good as straight ahead.
CLEAR_CURVATURE = 0.001


class NoExample(ValueError):
    """The request cannot be shown taking effect. The message says why."""


class Drive(NamedTuple):
    number: int
    run: replays.Run
    speed: list[float]
    requested: list[float]
    applied: list[float]
    min_clearance: float
    min_clearance_ms: int

    def has_ended(self, time_ms):
        return time_ms >= self.run.elapsed_ms

    def acceleration(self, time_ms):
        """The mean over the millisecond that begins now, from the recorded speeds.

        None at fixed speed and once the drive has ended, when there is no such millisecond.
        """
        if self.run.type == replays.DRIVE_TYPES["fixed_speed"] or self.has_ended(time_ms):
            return None
        return (self.speed[time_ms + 1] - self.speed[time_ms]) * 1000

    def distance(self, start_ms, end_ms):
        """About how far the center has gone, along the straight lines between the samples."""
        x, y = self.run.x, self.run.y
        return math.fsum(
            math.hypot(x[i + 1] - x[i], y[i + 1] - y[i]) for i in range(start_ms, end_ms)
        )

    def gate_time(self, gate):
        """When a gate was passed, or None. The finish counts only if the drive finished."""
        if gate.kind == "finish":
            return self.run.elapsed_ms if self.run.outcome == "finish" else None
        passed = self.run.checkpoints
        return passed[gate.number - 1].time_ms if gate.number <= len(passed) else None


class Split(NamedTuple):
    """The times of both drives at one gate. None for a drive that did not get there."""

    gate: str
    times: tuple[int | None, int | None]

    @property
    def is_common(self):
        return None not in self.times

    @property
    def first(self):
        """The number of the drive with the shorter time, or None for equal times."""
        a, b = self.times
        return None if a == b else 1 if a < b else 2

    @property
    def gap_ms(self):
        return abs(self.times[0] - self.times[1])


class Example(NamedTuple):
    """One steering request and the tick at which it takes effect."""

    drive: Drive
    request_ms: int

    @property
    def applied_ms(self):
        return self.request_ms + self.drive.run.delay_ms

    @property
    def requested(self):
        return self.drive.requested[self.request_ms // TICK_MS]

    @property
    def applied(self):
        return self.drive.applied[self.applied_ms // TICK_MS]

    @property
    def is_limited(self):
        return self.applied != self.requested

    @property
    def is_beyond_drawing(self):
        """Whether it asks for more than any vehicle can do, which is the most that is drawn."""
        return abs(self.requested) > MAX_CURVATURE

    def progress(self, waited_ms):
        """What has become of the request so many milliseconds after it."""
        time_ms = self.request_ms + waited_ms
        if time_ms >= self.applied_ms:
            if self.is_limited:
                return "Now the request takes effect, cut down by the limits."
            return "Now the request takes effect, unchanged."
        # The very first request of the drive takes effect after one delay.
        if time_ms < self.drive.run.delay_ms:
            return "On its way. No request has taken effect yet."
        return "On its way. The vehicle still follows older requests."


class Recording(NamedTuple):
    replay: replays.Replay
    track: str
    drives: list[Drive]

    @property
    def longest_ms(self):
        return max(drive.run.elapsed_ms for drive in self.drives)

    def clock(self, frame):
        """The time that a frame shows, which stops at the end of the longer drive."""
        return min(replays.FRAME_MS * (frame - 1), self.longest_ms)

    @property
    def splits(self):
        """One for each checkpoint and one for the finish."""
        return [
            Split(
                f"checkpoint {gate.number}" if gate.kind == "checkpoint" else "finish",
                tuple(drive.gate_time(gate) for drive in self.drives),
            )
            for gate in self.replay.road.gates
            if gate.kind != "start"
        ]

    def latest_split(self, time_ms):
        """The last gate that both drives have passed by now, or None."""
        passed = [split for split in self.splits if split.is_common and max(split.times) <= time_ms]
        return passed[-1] if passed else None


def parse(data):
    """Checks an export, given as bytes, and returns what the broadcast shows of it."""
    replay = replays.parse(data)
    root = replays.decode(data)
    track = root["track"]["name"].one_of(TRACKS)
    drives = [
        _drive(number, field, run)
        for number, (field, run) in enumerate(zip(root["runs"].items(), replay.runs), 1)
    ]
    return Recording(replay, track, drives)


def _drive(number, field, run):
    if run.delay_ms > MAX_DELAY_MS or run.delay_ms % TICK_MS:
        field["delay_ms"].fail(f"is not a multiple of {TICK_MS} from 0 to {MAX_DELAY_MS}")
    samples, count = field["samples"], run.elapsed_ms + 1
    speed = samples["speed"].column(math.inf, count)
    for i, value in enumerate(speed):
        if not 0.0 <= value <= MAX_SPEED:
            samples["speed"].items()[i].fail(f"is not from 0 to {MAX_SPEED:g} m/s")
    if run.type == replays.DRIVE_TYPES["fixed_speed"] and min(speed) != max(speed):
        samples["speed"].fail("changes, although the drive has a fixed speed")
    clearance = samples["clearance"].column(replays.MAX_COORDINATE, count)
    lowest = field["min_clearance"]
    value = lowest["value"].number()
    time_ms = lowest["time_ms"].integer(0, run.elapsed_ms)
    if value != min(clearance) or time_ms != clearance.index(value):
        lowest.fail("is not the first of the lowest entries of samples.clearance")
    controls, ticks = field["controls"], -(-run.elapsed_ms // TICK_MS)
    requested = controls["requested_curvature"].column(math.inf, ticks)
    applied = controls["applied_curvature"].column(math.inf, ticks)
    for tick, curvature in enumerate(applied):
        source = tick - run.delay_ms // TICK_MS
        # A limit takes something off a request and never turns it around.
        low, high = sorted((0.0, requested[source] if source >= 0 else 0.0))
        if not (low <= curvature <= high and abs(curvature) <= MAX_CURVATURE):
            controls["applied_curvature"].items()[tick].fail(
                "is not what the delay and the limits can make of the requests"
            )
    return Drive(number, run, speed, requested, applied, value, time_ms)


def is_eligible(drive, request_ms):
    """Whether a request asks for a turn and takes effect later, before the drive ends."""
    return _obstacle(drive, request_ms) is None


def _obstacle(drive, request_ms):
    run = drive.run
    if request_ms < 0 or request_ms % TICK_MS:
        return f"{request_ms} ms is not a multiple of {TICK_MS} ms from 0 on"
    if request_ms >= run.elapsed_ms:
        return (
            f"drive {drive.number} has no request at {request_ms} ms, "
            f"it ends at {run.elapsed_ms} ms"
        )
    if run.delay_ms == 0:
        return f"drive {drive.number} has no steering delay"
    if drive.requested[request_ms // TICK_MS] == 0:
        return f"drive {drive.number} asks for no turn at {request_ms} ms"
    if request_ms + run.delay_ms >= run.elapsed_ms:
        return (
            f"what drive {drive.number} asks for at {request_ms} ms would take effect at "
            f"{request_ms + run.delay_ms} ms, and the drive ends at {run.elapsed_ms} ms"
        )
    return None


def pick(recording, number, request_ms):
    """The example that somebody asked for."""
    if number not in (1, 2):
        raise NoExample(f"there is no drive {number}, only 1 and 2")
    drive = recording.drives[number - 1]
    if problem := _obstacle(drive, request_ms):
        raise NoExample(problem)
    return Example(drive, request_ms)


def choose(recording):
    """The example to show if nobody asked for one, or None if no request is worth it.

    The earliest clear request against the turn that the vehicle is still making, and
    without one the earliest clear request. Drive 1 comes first at the same time.
    """
    best = None
    for drive in recording.drives:
        for tick, request in enumerate(drive.requested):
            time_ms = tick * TICK_MS
            if abs(request) < CLEAR_CURVATURE or not is_eligible(drive, time_ms):
                continue
            applied = drive.applied[tick]
            turns_back = abs(applied) >= CLEAR_CURVATURE and (applied > 0) != (request > 0)
            rank = (not turns_back, time_ms, drive.number)
            if best is None or rank < best[0]:
                best = rank, Example(drive, time_ms)
    return best and best[1]


def seconds(time_ms, width=0):
    """Whole milliseconds as seconds, every digit of them."""
    return f"{time_ms // 1000:0{width}}.{time_ms % 1000:03}"


def direction(curvature):
    return "LEFT" if curvature > 0 else "RIGHT" if curvature < 0 else "STRAIGHT"


def curvature_text(curvature):
    """At most 9 characters for every double, and 0 only for 0."""
    if curvature == 0:
        return "0.0000"
    if 0.001 <= abs(curvature) < 100:
        return f"{curvature:+.4f}"
    return f"{curvature:+.1e}"


def clearance_text(clearance):
    """With a unit. A small overlap keeps its sign and does not become 0."""
    if clearance == 0:
        return "0.000 m"
    if abs(clearance) >= 0.01:
        return f"{clearance:+.3f} m"
    if abs(clearance) >= 0.00001:
        return f"{clearance * 1000:+.2f} mm"
    return f"{clearance:+.1e} m"


def distance_text(distance):
    return "<0.01 m" if 0 < distance < 0.01 else f"{distance:.2f} m"


def acceleration_text(acceleration):
    """The value and a word for it, which never says more than the digits show."""
    text = f"{acceleration:+.1f}"
    if float(text) == 0:
        return "0.0", "STEADY"
    return text, "ACCELERATING" if acceleration > 0 else "BRAKING"
