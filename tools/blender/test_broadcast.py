import contextlib
import io
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import broadcast
import telemetry
from documents import document, encoded, run

SCRIPT = Path(__file__).with_name("broadcast.py")

# Stands in for ffmpeg: it takes the frames, and the tests say how it ends.
FAKE_FFMPEG = """#!{python}
import os, sys
if "-encoders" in sys.argv:
    print(" V..... libx264 ")
    sys.exit(0)
if "framemd5" in sys.argv:
    print("#format\\n" + "0, 0\\n" * {frames})
    sys.exit(0)
open(sys.argv[-1], "xb").write(b"movie")
sys.stdin.buffer.read({takes})
print("a reason", file=sys.stderr)
os._exit({status})
"""


class Picture:
    def save(self, file, kind):
        file.write(kind.encode())

    def tobytes(self):
        return bytes(1_000_000)


class Command(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.good = self.directory / "good.json"
        self.good.write_bytes(encoded(document()))
        self.output = self.directory / "output"

    def run_script(self, *arguments):
        # -S leaves out installed packages, so this never finds Pillow.
        result = subprocess.run(
            [sys.executable, "-B", "-S", str(SCRIPT), *map(str, arguments)],
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.stdout, "")
        self.assertNotIn("Traceback", result.stderr)
        return result.returncode, result.stderr

    def test_an_existing_output_is_refused_and_stays_as_it_is(self):
        self.output.mkdir()
        kept = self.output / broadcast.MOVIE
        kept.write_text("mine")
        nowhere = self.directory / "nowhere"
        nowhere.symlink_to(self.directory / "absent")
        for path in (self.output, kept, nowhere, f"{nowhere}/", "", "."):
            status, message = self.run_script(self.good, self.directory, path)
            self.assertEqual(status, 1)
            self.assertIn("already exists", message)
        self.assertEqual(kept.read_text(), "mine")
        self.assertFalse((self.directory / "absent").exists())

    def test_a_bad_input_leaves_no_output(self):
        bad = self.directory / "bad.json"
        bad.write_text("{}")
        for path, expected in (
            (bad, "schema is missing"),
            (self.directory / "absent.json", "absent"),
        ):
            status, message = self.run_script(path, self.directory, self.output)
            self.assertEqual(status, 1)
            self.assertIn(expected, message)
            self.assertFalse(self.output.exists())

    def test_bad_options(self):
        files = (self.good, self.directory, self.output)
        for options in (
            ("more",),
            ("--unverified",),
            ("--names", "A"),
            ("--names", "A", ""),
            ("--names", "A", "   "),
            ("--names", "A", "a" * 17),
            ("--names", "A", "-_. +"),
            ("--names", "A", "J\u00f6rg"),
            ("--names", "A", "a\nb"),
            ("--names", "A", "\u0663"),
            ("--steering", "1"),
            ("--steering", "3", "100"),
            ("--steering", "1", "105"),
            ("--steering", "1", "-10"),
            ("--steering", "1", "1e3"),
            ("--steering", "1", "9" * 5000),
            ("--steering", "1", "1000"),
        ):
            status, message = self.run_script(*files, *options)
            self.assertEqual(status, 2, (options, message))
            self.assertFalse(self.output.exists())

    def test_names_that_begin_like_an_option(self):
        parser = broadcast._parser()
        for names in (["-A", "--b"], ["Dr. X-1", "+2_"], ["a" * 16, " padded "]):
            arguments = ["a", "b", "c", "--names", *names, "--steering", "1", "20"]
            options = parser.parse_args(broadcast._protected(arguments))
            self.assertEqual(options.names, [name.strip() for name in names])
            self.assertEqual(options.steering, [1, 20])

    def test_names_that_are_options_elsewhere(self):
        parser = broadcast._parser()
        for name in ("-h", "--help", "--names", "--steering"):
            for names in ([name, "Bob"], ["Bob", name], [name, name]):
                for before, after in (([], ["--unverified-frames"]), (["--unverified-frames"], [])):
                    arguments = ["a", "b", "c", *before, "--names", *names, *after]
                    options = parser.parse_args(broadcast._protected(arguments))
                    self.assertEqual(options.names, names)
                    self.assertTrue(options.unverified_frames)
                    self.assertIsNone(options.steering)

    def test_options_outside_the_names_stay_options(self):
        result = subprocess.run(
            [sys.executable, "-B", "-S", str(SCRIPT), "--names", "-h", "Bob", "-h"],
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 0)
        self.assertIn("usage: broadcast.py", result.stdout)
        # The names end after two, and the last --names counts.
        arguments = [
            "a",
            "b",
            "c",
            "--names",
            "-h",
            "B",
            "--names",
            "C",
            "-h",
            "--steering",
            "2",
            "30",
        ]
        options = broadcast._parser().parse_args(broadcast._protected(arguments))
        self.assertEqual((options.names, options.steering), (["C", "-h"], [2, 30]))
        self.assertEqual(broadcast._protected(["--", "--names", "-h"]), ["--", "--names", "-h"])

    def test_a_missing_dependency_is_named(self):
        (self.directory / "bin").mkdir()
        for content, expected in (
            (None, "ffmpeg, and there is none"),
            ("#!/bin/sh\necho ' V..... libx265 '\n", "no libx264"),
            ("#!/bin/sh\necho ' V..... libx264 '\n", "Pillow"),
        ):
            if content:
                program = self.directory / "bin" / "ffmpeg"
                program.write_text(content)
                program.chmod(0o755)
            with mock.patch.dict(os.environ, PATH=str(self.directory / "bin")):
                status, message = self.run_script(self.good, self.directory, self.output)
            self.assertEqual(status, 1)
            self.assertIn(expected, message)
            self.assertFalse(self.output.exists())


class Film(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name) / "a b;$(x) \u00fc%d"
        self.directory.mkdir()

    def film(self, frames=5, takes=-1, status=0, pictures=None):
        program = self.directory.parent / "ffmpeg"
        program.write_text(
            FAKE_FFMPEG.format(python=sys.executable, frames=frames, takes=takes, status=status)
        )
        program.chmod(0o755)
        pictures = pictures or [(Picture(), 2, "a.png"), (Picture(), 3, None)]
        show = SimpleNamespace(pictures=lambda _: iter(pictures))
        return broadcast.film(show, None, str(program), self.directory)

    def files(self):
        return sorted(path.name for path in self.directory.iterdir())

    def test_the_movie_gets_its_name_at_the_end(self):
        self.assertEqual(self.film(), 5)
        self.assertEqual(self.files(), ["a.png", broadcast.MOVIE])

    def test_a_movie_that_somebody_else_made_stays(self):
        path = self.directory / broadcast.MOVIE

        def late(make):
            def pictures():
                yield Picture(), 2, None
                make()
                yield Picture(), 3, None

            with self.assertRaisesRegex(FileExistsError, "broadcast.mp4 has appeared"):
                self.film(pictures=pictures())
            # What was made is still there under the other name.
            self.assertEqual((self.directory / broadcast.PARTIAL).read_bytes(), b"movie")

        late(lambda: path.write_bytes(b"mine"))
        self.assertEqual(path.read_bytes(), b"mine")
        for entry in self.directory.iterdir():
            entry.unlink()
        late(lambda: path.symlink_to(self.directory / "absent"))
        self.assertTrue(path.is_symlink())
        self.assertFalse((self.directory / "absent").exists())

    def test_without_links_it_stops_before_the_work(self):
        with (
            mock.patch.object(os, "link", side_effect=OSError(45, "Operation not supported")),
            mock.patch.object(broadcast, "Encoder") as encoder,
            self.assertRaisesRegex(RuntimeError, "no hard links"),
        ):
            self.film()
        encoder.assert_not_called()
        self.assertEqual(self.files(), [])

    def test_no_failure_leaves_a_movie_with_the_final_name(self):
        for options, expected in (
            ({"status": 3}, "status 3: a reason"),
            ({"takes": 10, "status": 3}, "status 3: a reason"),
            ({"takes": 10}, "stopped before the end"),
            ({"frames": 4}, "has 4 frames and not 5"),
        ):
            with self.assertRaisesRegex(RuntimeError, expected):
                self.film(**options)
            self.assertNotIn(broadcast.MOVIE, self.files())
            for path in self.directory.iterdir():
                path.unlink()

    def test_the_encoder_is_gone_after_an_error_while_drawing(self):
        def pictures():
            yield Picture(), 1, None
            raise KeyboardInterrupt

        processes = []

        def start(*arguments, **options):
            processes.append(REAL_POPEN(*arguments, **options))
            return processes[-1]

        with mock.patch.object(subprocess, "Popen", start):
            with self.assertRaises(KeyboardInterrupt):
                self.film(pictures=pictures())
        self.assertIsNotNone(processes[0].returncode)
        self.assertTrue(processes[0].stdin.closed)
        self.assertNotIn(broadcast.MOVIE, self.files())

    def test_a_relative_path_to_ffmpeg_works_from_the_output_too(self):
        place = self.directory.parent
        (place / "good.json").write_bytes(encoded(document()))
        program = place / "real ffmpeg"
        program.write_text(FAKE_FFMPEG.format(python=sys.executable, frames=5, takes=-1, status=0))
        program.chmod(0o755)
        (place / "bin").mkdir()
        (place / "bin" / "ffmpeg").symlink_to(program)
        show = mock.Mock(**{"artwork.fonts.name": "none"})
        show.pictures.return_value = [(Picture(), 5, None)]
        frames = SimpleNamespace(is_verified=True, length=1, read=lambda *_: b"")
        printed = io.StringIO()
        with (
            contextlib.chdir(place),
            mock.patch.dict(os.environ, PATH="bin"),
            mock.patch.object(broadcast, "_show", return_value=show),
            mock.patch.object(broadcast.sequence, "Sequence", return_value=frames),
            contextlib.redirect_stdout(printed),
            contextlib.redirect_stderr(printed),
        ):
            status = broadcast.main(["good.json", "lap", "show"])
        self.assertEqual(status, 0, printed.getvalue())
        self.assertEqual((place / "show" / broadcast.MOVIE).read_bytes(), b"movie")

    def test_a_failure_while_drawing_is_reported(self):
        good = self.directory / "good.json"
        good.write_bytes(encoded(document()))
        printed = io.StringIO()
        frames = SimpleNamespace(is_verified=True, length=1, read=lambda *_: b"")
        with (
            mock.patch.object(broadcast, "_find_ffmpeg"),
            mock.patch.object(broadcast, "_show"),
            mock.patch.object(broadcast.sequence, "Sequence", return_value=frames),
            mock.patch.object(broadcast, "film", side_effect=OSError("no space left")),
            contextlib.redirect_stdout(printed),
            contextlib.redirect_stderr(printed),
        ):
            status = broadcast.main([str(good), "lap", str(self.directory / "show")])
        self.assertEqual(status, 1)
        self.assertIn("no space left", printed.getvalue())
        self.assertIn("incomplete", printed.getvalue())
        self.assertNotIn("Wrote", printed.getvalue())


REAL_POPEN = subprocess.Popen


class Order(unittest.TestCase):
    """What the film shows and for how long, without drawing it."""

    def pictures(self, example=True):
        runs = [run(False, "finish", 1010, 5.0), run(False, "exit", 333, 5.0)]
        recording = telemetry.parse(encoded(document(runs=runs)))
        example = telemetry.choose(recording) if example else None
        artwork = SimpleNamespace(
            lap=lambda panels, time, intro=0: ("lap", panels, time, intro),
            results=lambda: "results",
        )
        steering = SimpleNamespace(step=lambda waited: ("steering", waited)) if example else None
        show = broadcast.Show(recording, example, artwork, steering)
        with mock.patch.object(broadcast, "_panels", lambda frames, frame: frame):
            return list(show.pictures(SimpleNamespace(length=recording.replay.last_frame)))

    def test_the_lap_has_every_pair_once_and_at_its_time(self):
        lap = [
            (image, hold)
            for image, hold, _ in self.pictures()
            if image[0] == "lap" and not image[3]
        ]
        # The slide of the introduction ends on the first pair, and the last one is held.
        self.assertEqual(lap[0], (("lap", 1, 0, 0), 1))
        moving, held = lap[1:-1], lap[-1]
        self.assertEqual([image[1] for image, _ in moving], list(range(1, 53)))
        self.assertEqual([image[2] for image, _ in moving], [*range(0, 1001, 20), 1010])
        self.assertEqual({hold for _, hold in moving}, {1})
        self.assertEqual(held, (("lap", 52, 1010, 0), broadcast.LAP_END))

    def test_the_opening_shows_only_the_first_pair(self):
        opening = [
            (image, hold) for image, hold, _ in self.pictures() if image[0] == "lap" and image[3]
        ]
        self.assertEqual({image[1:3] for image, _ in opening}, {(1, 0)})
        self.assertEqual(sum(hold for _, hold in opening) + 1, broadcast.OPENING)

    def test_the_wait_has_a_frame_for_each_millisecond_between_two_holds(self):
        steps = [(image[1], hold) for image, hold, _ in self.pictures() if image[0] == "steering"]
        # The delay is 100 ms, so the effect is seen 100 frames after the request.
        self.assertEqual([waited for waited, _ in steps], list(range(101)))
        self.assertEqual(steps[0][1], 1 + broadcast.STEERING_START)
        self.assertEqual(steps[-1][1], 1 + broadcast.STEERING_END)
        self.assertEqual({hold for _, hold in steps[1:-1]}, {1})

    def test_the_results_come_last_and_each_still_once(self):
        for example, stills in (
            (True, broadcast.STILLS),
            (False, broadcast.STILLS[:2] + broadcast.STILLS[3:]),
        ):
            pictures = self.pictures(example)
            self.assertEqual(pictures[-1], ("results", broadcast.RESULTS, broadcast.STILLS[-1]))
            self.assertEqual(tuple(still for *_, still in pictures if still), stills)
            self.assertEqual(any(image[0] == "steering" for image, *_ in pictures), example)


if __name__ == "__main__":
    unittest.main()
