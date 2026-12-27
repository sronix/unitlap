import json
import unittest

import replay
from documents import document, encoded, run


def parse(content):
    return replay.parse(encoded(content))


class Timing(unittest.TestCase):
    def test_frames_are_20_ms_apart_from_the_start_on(self):
        for time_ms, frame in [
            (0, 1),
            (1, 2),
            (19, 2),
            (20, 2),
            (21, 3),
            (8772, 440),
            (12815, 642),
            (15000, 751),
        ]:
            self.assertEqual(replay.frame_at_or_after(time_ms), frame, time_ms)

    def test_every_frame_shows_an_exact_sample(self):
        content = document()
        for i, samples in enumerate(item["samples"] for item in content["runs"]):
            # Values that rounding or another index would change.
            samples["x"] = [-25.0 + i + k / 777 for k in range(len(samples["x"]))]
        drives = parse(content)
        self.assertEqual(drives.last_frame, 52)
        for source, drive in zip(content["runs"], drives.runs):
            samples = source["samples"]
            for frame in range(1, 53):
                index = min(20 * (frame - 1), source["elapsed_ms"])
                expected = tuple(samples[name][index] for name in ("x", "y", "heading"))
                self.assertEqual(drive.pose(frame), expected)

    def test_both_drives_end_on_their_last_sample_and_stay_there(self):
        drives = parse(document())
        # 1010 and 333 ms are not multiples of 20 ms.
        for drive, end in zip(drives.runs, (52, 18)):
            last = (drive.x[-1], drive.y[-1], drive.heading[-1])
            self.assertNotEqual(drive.pose(end - 1), last)
            for frame in range(end, 60):
                self.assertEqual(drive.pose(frame), last)

    def test_events_are_on_the_first_frame_that_shows_them(self):
        runs = [
            run(True, "finish", 1010, 60.0, [240, 241, 1009]),
            run(True, "timeout", 15000, 1.0, [14999]),
        ]
        finished, late = parse(document(True, runs)).runs
        self.assertEqual(
            [(event.label, event.frame) for event in finished.events],
            [
                ("checkpoint 1 240 ms", 13),
                ("checkpoint 2 241 ms", 14),
                ("checkpoint 3 1009 ms", 52),
                ("finish 1010 ms", 52),
            ],
        )
        self.assertEqual(
            [event.label for event in late.events], ["checkpoint 1 14999 ms", "timeout 15000 ms"]
        )


class Reading(unittest.TestCase):
    def test_doubles_keep_every_digit(self):
        content = document()
        text = json.dumps(content).replace('"x": [-25.0, ', '"x": [-24.999999999999996, ')
        # The road starts there too, within its tolerance.
        self.assertEqual(replay.parse(text.encode()).runs[0].x[0], -24.999999999999996)

    def test_the_order_and_the_kinds_of_the_drives_are_kept(self):
        runs = [
            run(False, "exit", 40, 5.0, kind="changing_speed"),
            run(False, "timeout", 15000, 1.0),
        ]
        for order in (runs, runs[::-1]):
            drives = parse(document(runs=order)).runs
            self.assertEqual(
                [drive.outcome for drive in drives], [item["outcome"] for item in order]
            )
            self.assertEqual({drive.type for drive in drives}, {"changing speed", "fixed speed"})

    def test_unknown_fields_and_whole_numbers_are_fine(self):
        content = document()
        content["new"] = content["track"]["new"] = content["runs"][0]["new"] = {"a": [None]}
        content["track"]["road_width"] = 4
        content["runs"][0]["samples"]["y"][0] = 0
        self.assertEqual(parse(content).runs[0].y[0], 0.0)

    def test_what_is_not_json(self):
        good = encoded(document())
        for data in (b"", b"{", good[:-1], b"\xff\xfe\xfd", b"[" * 200_000, good + b"x"):
            with self.assertRaises(replay.BadReplay):
                replay.parse(data)


def _set(*path, value):
    def change(content):
        for key in path[:-1]:
            content = content[key]
        content[path[-1]] = value

    return change


def _drop(*path):
    def change(content):
        for key in path[:-1]:
            content = content[key]
        del content[path[-1]]

    return change


NAN, INFINITY = float("nan"), float("inf")
ROAD, SAMPLES = ("track", "road"), ("runs", 0, "samples")

MALFORMED = [
    ("schema", _set("schema", value="other")),
    ("schema is missing", _drop("schema")),
    ("schema_version", _set("schema_version", value=2)),
    ("schema_version", _set("schema_version", value=True)),
    ("schema_version", _set("schema_version", value="1")),
    ("sample_period_ms", _set("sample_period_ms", value=2)),
    ("control_period_ms", _set("control_period_ms", value=20)),
    ("vehicle.disk_radius", _set("vehicle", "disk_radius", value=1.2)),
    ("vehicle is not an object", _set("vehicle", value=[])),
    ("track.road does not end where it starts", _set("track", "closed", value=True)),
    ("track.closed", _set("track", "closed", value=0)),
    ("track.closed", _set("track", "closed", value=None)),
    ("track.road_width", _set("track", "road_width", value=5.0)),
    ("track.road.distance", _set("track", "length", value=21.0)),
    ("track.road.distance", _set(*ROAD, "distance", 5, value=0.4)),
    ("track.road.distance", _set(*ROAD, "distance", value=[])),
    ("track.road.x has 3 entries", _set(*ROAD, "x", value=[0.0, 1.0, 2.0])),
    ("track.road.left_y is missing", _drop(*ROAD, "left_y")),
    ("track.road has edges at entry 7", _set(*ROAD, "left_y", 7, value=2.1)),
    ("track.road has edges at entry 7", _set(*ROAD, "heading", 7, value=3.14)),
    ("track.road.x[4] is not a number", _set(*ROAD, "x", 4, value="0")),
    ("track.gates", _set("track", "gates", value=[])),
    ("track.gates[0].kind", _set("track", "gates", 0, "kind", value="finish")),
    ("track.gates[1].number", _set("track", "gates", 1, "number", value=1)),
    ("track.gates[1] is not on the road", _set("track", "gates", 1, "distance", value=19.0)),
    ("track.gates[1].left has 3 entries", _set("track", "gates", 1, "left", value=[1.0, 2.0, 3.0])),
    ("track.gates[1] has ends", _set("track", "gates", 1, "left", value=[-5.0, 2.5])),
    ("runs has 1 drives", _drop("runs", 1)),
    ("runs[0].type", _set("runs", 0, "type", value="other")),
    ("runs[0].outcome", _set("runs", 0, "outcome", value="crash")),
    ("runs[0].outcome", _set("runs", 0, "outcome", value=["exit"])),
    ("runs[0].delay_ms", _set("runs", 0, "delay_ms", value=-10)),
    ("runs[0].elapsed_ms", _set("runs", 0, "elapsed_ms", value=1010.0)),
    ("runs[0].elapsed_ms", _set("runs", 0, "elapsed_ms", value=0)),
    ("runs[0].elapsed_ms", _set("runs", 0, "elapsed_ms", value=15001)),
    ("runs[0].elapsed_ms", _set("runs", 0, "outcome", value="timeout")),
    ("runs[0].samples.x has 1011 entries", _set("runs", 0, "elapsed_ms", value=1009)),
    ("runs[0].samples.y has 1010 entries", _drop(*SAMPLES, "y", 3)),
    ("runs[0].samples.heading is missing", _drop(*SAMPLES, "heading")),
    ("runs[0].checkpoints[0]", _set("runs", 0, "checkpoints", value=[{"number": 1, "time_ms": 5}])),
    ("NaN", _set(*SAMPLES, "x", 5, value=NAN)),
    ("Infinity", _set(*SAMPLES, "heading", 5, value=INFINITY)),
    ("-Infinity", _set(*ROAD, "x", 5, value=-INFINITY)),
    ("runs[0].samples.x[5]", _set(*SAMPLES, "x", 5, value=1e39)),
    ("runs[0].samples.x[5]", _set(*SAMPLES, "x", 5, value=10**400)),
    ("runs[0].samples.heading[1010]", _set(*SAMPLES, "heading", 1010, value=-101.0)),
    ("runs[0].samples.y[0] is not a number", _set(*SAMPLES, "y", 0, value=True)),
    ("runs[0].samples.y[0] is not a number", _set(*SAMPLES, "y", 0, value=None)),
]

MALFORMED_CIRCUITS = [
    ("track.gates[2].number", _set("track", "gates", 2, "number", value=3)),
    ("track.gates[2].distance", _set("track", "gates", 2, "distance", value=1.0)),
    ("track.gates has checkpoints", _set("track", "closed", value=False)),
    ("runs[0].checkpoints[1].number", _set("runs", 0, "checkpoints", 1, "number", value=3)),
    ("runs[0].checkpoints[1].time_ms", _set("runs", 0, "checkpoints", 1, "time_ms", value=250)),
    ("runs[0].checkpoints[2].time_ms", _set("runs", 0, "checkpoints", 2, "time_ms", value=1011)),
    ("runs[0].checkpoints does not have every", _drop("runs", 0, "checkpoints", 2)),
]


class Malformed(unittest.TestCase):
    def test_the_documents_are_good_before_the_change(self):
        for closed in (False, True):
            self.assertEqual(parse(document(closed)).road.closed, closed)

    def test_the_message_names_the_place(self):
        for closed, cases in ((False, MALFORMED), (True, MALFORMED_CIRCUITS)):
            for expected, change in cases:
                content = document(closed)
                change(content)
                with self.subTest(expected), self.assertRaises(replay.BadReplay) as raised:
                    parse(content)
                self.assertIn(expected, str(raised.exception))

    def test_a_number_that_overflows(self):
        text = json.dumps(document()).replace('"x": [-25.0, ', '"x": [1e999, ', 1)
        with self.assertRaisesRegex(replay.BadReplay, r"x\[0\] is not a finite number"):
            replay.parse(text.encode())


if __name__ == "__main__":
    unittest.main()
