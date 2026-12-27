import contextlib
import io
import os
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import render
import replay
from documents import document, encoded

SCRIPT = Path(__file__).with_name("render.py")


class Command(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.good = self.directory / "good.json"
        self.good.write_bytes(encoded(document()))
        self.output = self.directory / "output"

    def run_script(self, *arguments):
        # -S leaves out installed packages, so this never starts Blender.
        result = subprocess.run(
            [sys.executable, "-B", "-S", str(SCRIPT), *map(str, arguments)],
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.stdout, "")
        return result.returncode, result.stderr

    def main(self, *arguments, draw=None):
        printed = io.StringIO()
        with (
            mock.patch.object(render, "_check_blender"),
            mock.patch.object(render, "draw", draw or mock.Mock()) as drawn,
            contextlib.redirect_stdout(printed),
            contextlib.redirect_stderr(printed),
        ):
            return render.main([str(argument) for argument in arguments]), printed.getvalue(), drawn

    def test_an_existing_output_is_refused_and_stays_as_it_is(self):
        self.output.mkdir()
        kept = self.output / "drive_1.blend"
        kept.write_text("mine")
        link, nowhere = self.directory / "link", self.directory / "nowhere"
        link.symlink_to(self.output)
        nowhere.symlink_to(self.directory / "absent")
        for path in (self.output, kept, link, nowhere, f"{nowhere}/", f"{self.output}/"):
            status, message = self.run_script(self.good, path)
            self.assertEqual(status, 1)
            self.assertIn("already exists", message)
        self.assertEqual(kept.read_text(), "mine")
        self.assertFalse((self.directory / "absent").exists())

    def test_an_output_that_appears_later_is_refused_too(self):
        with mock.patch.object(os.path, "lexists", return_value=False):
            self.output.symlink_to(self.directory / "absent")
            status, _, drawn = self.main(self.good, self.output)
        self.assertEqual(status, 1)
        drawn.assert_not_called()
        self.assertFalse((self.directory / "absent").exists())

    def test_a_bad_input_leaves_no_output(self):
        bad = self.directory / "bad.json"
        bad.write_text("{}")
        for path, expected in (
            (bad, "schema is missing"),
            (self.directory / "absent.json", "absent.json"),
            (self.directory, "directory"),
        ):
            status, message = self.run_script(path, self.output)
            self.assertEqual(status, 1)
            self.assertIn(expected, message)
            self.assertFalse(self.output.exists())

    def test_bad_options(self):
        cases = [
            (),
            (self.good,),
            (self.good, self.output, "more"),
            (self.good, self.output, "--seq"),
        ]
        cases += [
            (self.good, self.output, f"--frame={value}")
            for value in ("0", "-1", "1.5", "x", "", "53", "1_0", "9" * 5000)
        ]
        for arguments in cases:
            status, message = self.run_script(*arguments)
            self.assertEqual(status, 2, message)
            self.assertFalse(self.output.exists())

    def test_without_blender_there_is_a_message_and_no_output(self):
        status, message = self.run_script(self.good, self.output)
        self.assertEqual(status, 1)
        self.assertIn("bpy", message)
        self.assertNotIn("Traceback", message)
        self.assertFalse(self.output.exists())

    def test_inside_blender_it_stops_before_anything_else(self):
        code = (
            "import runpy, sys, types; sys.modules['bpy'] = types.ModuleType('bpy'); "
            "runpy.run_path(sys.argv[1], run_name='__main__')"
        )
        result = subprocess.run(
            [sys.executable, "-B", "-c", code, str(SCRIPT)], capture_output=True, text=True
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("not inside Blender", result.stderr)

    def test_the_frame_and_the_sequences_are_chosen(self):
        for i, (options, frame, sequences) in enumerate(
            [((), 26, False), (("--frame", "52"), 52, False), (("--sequences",), 26, True)]
        ):
            output = self.directory / f"output {i}"
            status, printed, drawn = self.main(self.good, output, *options)
            self.assertEqual(status, 0)
            self.assertTrue(output.is_dir())
            self.assertEqual(drawn.call_args.args[1:], (output.resolve(), frame, sequences))
            self.assertIn(f"previews of frame {frame}", printed)

    def test_a_failure_is_reported_and_the_output_stays(self):
        def draw(replay, directory, *_):
            (directory / "drive_1.blend").write_text("half")
            raise RuntimeError("no space left")

        status, printed, _ = self.main(self.good, self.output, draw=draw)
        self.assertEqual(status, 1)
        self.assertIn("no space left", printed)
        self.assertIn("incomplete", printed)
        self.assertNotIn("Wrote", printed)
        self.assertTrue((self.output / "drive_1.blend").exists())

    def test_the_summary_has_the_exact_results(self):
        text = render.summary(replay.parse(encoded(document(True))))
        for part in (
            "Drive 1 (cyan, fixed speed, 100 ms delay) finished at 1010 ms, frame 52",
            "checkpoint 3 at 750 ms, frame 39",
            "Drive 2 (orange, fixed speed, 100 ms delay) left the road (exit) at 333 ms, frame 18",
            "held where it ended through frame 52",
            "52 frames at 50 per second, 1.04 s of video",
            "only 10 ms after the one before it",
        ):
            self.assertIn(part, text)

    def test_only_a_whole_image_of_the_right_size_counts(self):
        def png(width, height, end=b"\0\0\0\0IEND\xaeB`\x82"):
            return (
                b"\x89PNG\r\n\x1a\n\0\0\0\rIHDR"
                + struct.pack(">II", width, height)
                + b"\x08\x02\0\0\0"
                + end
            )

        path = self.directory / "image.png"
        path.write_bytes(png(960, 1080))
        render.check_image(path)
        for data in (b"", png(1080, 960), png(960, 1080, b"")):
            path.write_bytes(data)
            with self.assertRaises(RuntimeError):
                render.check_image(path)
        with self.assertRaises(OSError):
            render.check_image(self.directory / "absent.png")


if __name__ == "__main__":
    unittest.main()
