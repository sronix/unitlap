import math
import unittest

import replay
import telemetry
from documents import document, encoded, run


def recording(*runs, closed=False):
    return telemetry.parse(encoded(document(closed, list(runs))))


def steered(requested, applied=None, delay_ms=20, elapsed_ms=None, **options):
    """A drive with these requests. Without a limit, each applies after the delay."""
    elapsed_ms = elapsed_ms or 10 * len(requested)
    item = run(False, "exit", elapsed_ms, 5.0, **options)
    item["delay_ms"] = delay_ms
    late = ([0.0] * (delay_ms // 10) + requested)[: len(requested)]
    item["controls"]["requested_curvature"] = requested
    item["controls"]["applied_curvature"] = applied or late
    return item


STRAIGHT = steered([0.0] * 10)


class Clock(unittest.TestCase):
    def test_each_frame_has_its_time_and_the_last_one_the_exact_end(self):
        drives = recording(run(False, "finish", 1010, 5.0), run(False, "exit", 333, 5.0))
        self.assertEqual(
            [drives.clock(frame) for frame in (1, 2, 51, 52, 60)], [0, 20, 1000, 1010, 1010]
        )
        self.assertEqual(drives.replay.last_frame, 52)

    def test_a_drive_ends_at_its_own_time(self):
        long, short = recording(
            run(False, "finish", 1010, 5.0), run(False, "exit", 333, 5.0)
        ).drives
        self.assertEqual(
            [short.has_ended(time) for time in (320, 332, 333, 340)], [False, False, True, True]
        )
        self.assertFalse(long.has_ended(1000))


class Splits(unittest.TestCase):
    def pair(self, first, second, ends=((1010, "finish"), (1010, "finish"))):
        runs = [
            run(True, outcome, end, 5.0, passed)
            for passed, (end, outcome) in zip((first, second), ends)
        ]
        return recording(*runs, closed=True)

    def test_a_split_appears_once_both_have_passed_the_same_gate(self):
        # Both cross checkpoint 1 between two frames, and the leader changes at checkpoint 2.
        drives = self.pair([241, 500, 755], [243, 490, 755])
        self.assertIsNone(drives.latest_split(242))
        for time, gate, first, gap in (
            (243, "checkpoint 1", 1, 2),
            (499, "checkpoint 1", 1, 2),
            (500, "checkpoint 2", 2, 10),
            (755, "checkpoint 3", None, 0),
            (1009, "checkpoint 3", None, 0),
            (1010, "finish", None, 0),
        ):
            split = drives.latest_split(time)
            self.assertEqual((split.gate, split.first, split.gap_ms), (gate, first, gap), time)

    def test_the_order_of_the_drives_only_changes_the_numbers(self):
        a, b = (
            self.pair([240, 500, 755], [243, 490, 756]),
            self.pair([243, 490, 756], [240, 500, 755]),
        )
        for one, other in zip(a.splits, b.splits):
            self.assertEqual(one.times, other.times[::-1])
        self.assertEqual([split.first for split in a.splits], [1, 2, 1, None])
        self.assertEqual([split.first for split in b.splits], [2, 1, 2, None])

    def test_a_gate_that_one_drive_did_not_reach_has_no_split(self):
        drives = self.pair([240, 500, 755], [243], ((1010, "finish"), (400, "exit")))
        self.assertEqual(
            [split.times for split in drives.splits],
            [(240, 243), (500, None), (755, None), (1010, None)],
        )
        self.assertEqual(drives.latest_split(1010).gate, "checkpoint 1")

    def test_only_a_finish_passes_the_finish(self):
        outcomes = {"finish": 1010, "exit": 333, "timeout": 15000}
        for a, end_a in outcomes.items():
            for b, end_b in outcomes.items():
                drives = recording(run(False, a, end_a, 1.0), run(False, b, end_b, 1.0))
                (finish,) = drives.splits  # An open course has no other gate.
                expected = tuple(1010 if outcome == "finish" else None for outcome in (a, b))
                self.assertEqual(finish.times, expected)
                self.assertEqual(finish.is_common, a == b == "finish")


class Motion(unittest.TestCase):
    def test_the_acceleration_comes_from_neighboring_speeds(self):
        item = run(False, "timeout", 15000, 1.0, kind="changing_speed")
        speed = item["samples"]["speed"]
        speed[100:103] = [1.0, 1.004, 0.996]
        # A request that the speeds do not show has no influence.
        item["controls"]["requested_acceleration"][10] = 4.0
        drive = recording(item, run(False, "exit", 50, 5.0)).drives[0]
        self.assertAlmostEqual(drive.acceleration(100), 4.0)
        self.assertAlmostEqual(drive.acceleration(101), -8.0)
        self.assertEqual(drive.acceleration(14999), 0.0)
        self.assertIsNone(drive.acceleration(15000))

    def test_a_fixed_speed_has_no_acceleration(self):
        self.assertIsNone(recording(STRAIGHT, STRAIGHT).drives[0].acceleration(0))

    def test_the_distance_adds_up_the_steps_between_the_samples(self):
        item = run(True, "exit", 1000, 5.0)
        drive = recording(item, item, closed=True).drives[0]
        self.assertAlmostEqual(drive.distance(100, 300), 1.0, places=6)
        self.assertEqual(drive.distance(100, 100), 0.0)
        # Along the path and not straight to its end.
        straight = math.dist(
            (drive.run.x[0], drive.run.y[0]), (drive.run.x[1000], drive.run.y[1000])
        )
        self.assertGreater(drive.distance(0, 1000), straight + 0.01)


class Steering(unittest.TestCase):
    def chosen(self, *runs):
        example = telemetry.choose(recording(*runs))
        return example and (example.drive.number, example.request_ms)

    def test_a_request_and_its_effect_are_at_their_ticks(self):
        item = steered([0.0, 0.3, 0.2, -0.1, 0.0], [0.0, 0.0, 0.0, 0.08, 0.2])
        example = telemetry.pick(recording(STRAIGHT, item), 2, 10)
        self.assertEqual((example.request_ms, example.applied_ms), (10, 30))
        self.assertEqual((example.requested, example.applied), (0.3, 0.08))
        self.assertTrue(example.is_limited)
        self.assertFalse(telemetry.pick(recording(item, STRAIGHT), 1, 20).is_limited)

    def test_before_the_first_delay_there_is_no_older_request(self):
        nothing, older = "No request has taken effect yet", "still follows older requests"
        drives = recording(steered([0.1] * 20, delay_ms=50), STRAIGHT)
        for request, waited, expected in (
            (0, 0, nothing),
            (0, 49, nothing),
            (0, 50, "takes effect, unchanged"),
            (10, 39, nothing),
            (10, 40, older),  # The request of 0 ms arrives.
            (10, 49, older),
            (40, 0, nothing),
            (50, 0, older),
            (100, 0, older),
        ):
            example = telemetry.pick(drives, 1, request)
            self.assertIn(expected, example.progress(waited), (request, waited))
            tick = (request + waited) // 10
            self.assertEqual(expected == nothing, example.drive.applied[tick] == 0)

    def test_a_request_that_is_drawn_smaller_says_so(self):
        for request, applied, beyond in (
            (1.0, 0.08, True),
            (-0.2501, -0.25, True),
            (0.25, 0.25, False),
        ):
            item = steered([request] * 5, [0.0, 0.0, applied, applied, applied])
            example = telemetry.pick(recording(item, STRAIGHT), 1, 0)
            self.assertEqual(example.is_beyond_drawing, beyond)
            self.assertEqual(example.requested, request)
            limited = "cut down by the limits" in example.progress(20)
            self.assertEqual(limited, applied != request)

    def test_the_choice_prefers_a_request_against_the_present_turn(self):
        turns = steered([0.1, 0.1, 0.1, 0.1, -0.1, -0.1, -0.1, 0.0, 0.0])
        self.assertEqual(self.chosen(turns, STRAIGHT), (1, 40))
        # Later in the other drive, but it turns back there.
        ahead = steered([0.1] * 9)
        self.assertEqual(self.chosen(ahead, turns), (2, 40))
        self.assertEqual(self.chosen(turns, turns), (1, 40))

    def test_without_one_it_is_the_earliest_clear_request(self):
        early = steered([0.0, 0.0009, 0.001, 0.1, 0.1, 0.1])
        late = steered([0.0, 0.0, 0.0, -0.1, -0.1, -0.1])
        self.assertEqual(self.chosen(early, late), (1, 20))
        self.assertEqual(self.chosen(late, early), (2, 20))
        self.assertEqual(self.chosen(early, early), (1, 20))

    def test_a_present_turn_below_the_threshold_is_none(self):
        # At 30 ms the request turns back, but from almost straight ahead.
        item = steered([0.0, 0.0009, 0.1, -0.1, -0.1, -0.1, -0.1])
        self.assertEqual(self.chosen(item, STRAIGHT), (1, 40))

    def test_there_can_be_nothing_to_show(self):
        for item in (
            STRAIGHT,
            steered([0.1] * 9, delay_ms=0),
            steered([0.0009] * 9),
            steered([0.0, 0.0, 0.0, 0.1, 0.1]),  # They come too late to take effect.
        ):
            self.assertIsNone(self.chosen(item, STRAIGHT))

    def test_a_request_has_to_take_effect_before_the_end(self):
        # The last tick is at 40 ms, and at 50 ms there is none any more.
        item = steered([0.1] * 5)
        self.assertEqual(telemetry.pick(recording(item, item), 1, 20).applied_ms, 40)
        with self.assertRaisesRegex(telemetry.NoExample, "take effect at 50 ms"):
            telemetry.pick(recording(item, item), 1, 30)
        # One millisecond more, and the tick at 50 ms exists.
        item = steered([0.1] * 6, elapsed_ms=51)
        self.assertEqual(telemetry.pick(recording(item, item), 1, 30).applied_ms, 50)

    def test_what_cannot_be_picked(self):
        drives = recording(steered([0.0, 0.1, 0.1, 0.1, 0.1]), steered([0.1] * 5, delay_ms=0))
        for number, time, problem in (
            (0, 10, "no drive 0"),
            (3, 10, "no drive 3"),
            (1, 15, "not a multiple"),
            (1, -10, "not a multiple"),
            (1, 0, "asks for no turn"),
            (1, 50, "no request at 50 ms"),
            (1, 10**8, "no request at"),
            (2, 10, "no steering delay"),
        ):
            with self.assertRaisesRegex(telemetry.NoExample, problem):
                telemetry.pick(drives, number, time)

    def test_every_finite_request_can_be_picked(self):
        for request, applied in ((1.7976931348623157e308, 0.25), (-5e-324, -5e-324), (1e-9, 1e-9)):
            item = steered([request] * 5, [0.0, 0.0, applied, applied, applied])
            example = telemetry.pick(recording(item, STRAIGHT), 1, 10)
            self.assertEqual((example.requested, example.applied), (request, applied))


class Wording(unittest.TestCase):
    def test_times_keep_every_millisecond(self):
        self.assertEqual(telemetry.seconds(3767), "3.767")
        self.assertEqual(telemetry.seconds(5, 2), "00.005")
        self.assertEqual(telemetry.seconds(15000, 2), "15.000")

    def test_a_curvature_has_its_sign_and_is_short(self):
        for value, text, side in (
            (0.0, "0.0000", "STRAIGHT"),
            (-0.0, "0.0000", "STRAIGHT"),
            (-0.00217886, "-0.0022", "RIGHT"),
            (0.25, "+0.2500", "LEFT"),
            (99.99999, "+100.0000", "LEFT"),
            (0.0009, "+9.0e-04", "LEFT"),
            (-5e-324, "-4.9e-324", "RIGHT"),
            (1.7976931348623157e308, "+1.8e+308", "LEFT"),
        ):
            self.assertEqual(telemetry.curvature_text(value), text)
            self.assertLessEqual(len(text), 9)
            self.assertEqual(telemetry.direction(value), side)

    def test_a_small_overlap_stays_negative(self):
        for value, text in (
            (0.7599, "+0.760 m"),
            (-0.0123, "-0.012 m"),
            (-0.00066, "-0.66 mm"),
            (-0.00999999, "-10.00 mm"),
            (-0.00001, "-0.01 mm"),
            (-1.2e-9, "-1.2e-09 m"),
            (0.0, "0.000 m"),
        ):
            self.assertEqual(telemetry.clearance_text(value), text)

    def test_the_word_for_the_acceleration_fits_its_digits(self):
        for value, expected in (
            (4.0, ("+4.0", "ACCELERATING")),
            (-7.96, ("-8.0", "BRAKING")),
            (-0.04, ("0.0", "STEADY")),
            (0.0, ("0.0", "STEADY")),
        ):
            self.assertEqual(telemetry.acceleration_text(value), expected)

    def test_a_short_way_is_not_none(self):
        self.assertEqual(
            [telemetry.distance_text(value) for value in (0.0, 0.004, 1.65)],
            ["0.00 m", "<0.01 m", "1.65 m"],
        )


class Malformed(unittest.TestCase):
    def test_the_message_names_the_place(self):
        def samples(name, index, value):
            return lambda item: item["samples"][name].__setitem__(index, value)

        def controls(name, index, value):
            return lambda item: item["controls"][name].__setitem__(index, value)

        def field(name, value):
            return lambda item: item.__setitem__(name, value)

        for expected, change in (
            ("runs[0].delay_ms", field("delay_ms", 105)),
            ("runs[0].delay_ms", field("delay_ms", 210)),
            ("runs[0].samples.speed[5] is not from 0", samples("speed", 5, 20.1)),
            ("runs[0].samples.speed[5] is not from 0", samples("speed", 5, -0.1)),
            ("runs[0].samples.speed[5] is not a number", samples("speed", 5, None)),
            ("runs[0].samples.speed changes", samples("speed", 5, 5.1)),
            ("runs[0].samples.speed has 334", lambda item: item["samples"]["speed"].pop()),
            ("runs[0].samples.clearance has", lambda item: item["samples"]["clearance"].pop()),
            ("runs[0].min_clearance is not the first", samples("clearance", 9, -0.1)),
            ("runs[0].min_clearance is not the first", samples("clearance", 9, -0.0004)),
            (
                "runs[0].min_clearance.time_ms",
                field("min_clearance", {"value": 1.1, "time_ms": 400}),
            ),
            ("runs[0].min_clearance.value", field("min_clearance", {"value": None, "time_ms": 1})),
            ("requested_curvature has", lambda item: item["controls"]["requested_curvature"].pop()),
            ("applied_curvature has", lambda item: item["controls"]["applied_curvature"].pop()),
            ("requested_curvature[3]", controls("requested_curvature", 3, "1")),
            ("applied_curvature[3] is not what", controls("applied_curvature", 3, 0.01)),
            ("applied_curvature[12] is not what", controls("applied_curvature", 12, -0.01)),
            ("applied_curvature[12] is not what", controls("applied_curvature", 12, 0.03)),
            ("runs[0].controls is missing", lambda item: item.pop("controls")),
        ):
            content = document(runs=[run(False, "exit", 334, 5.0), STRAIGHT])
            change(content["runs"][0])
            with self.subTest(expected), self.assertRaises(replay.BadReplay) as raised:
                telemetry.parse(encoded(content))
            self.assertIn(expected, str(raised.exception))

    def test_an_applied_curvature_beyond_the_limit(self):
        item = steered([1.0] * 5, [0.0, 0.0, 0.26, 0.25, 0.25])
        with self.assertRaisesRegex(replay.BadReplay, "delay and the limits"):
            recording(item, STRAIGHT)

    def test_an_unknown_track(self):
        content = document()
        content["track"]["name"] = "other"
        with self.assertRaisesRegex(replay.BadReplay, "track.name"):
            telemetry.parse(encoded(content))


if __name__ == "__main__":
    unittest.main()
