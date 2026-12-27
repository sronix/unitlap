"""Checks the broadcast with the real Pillow and ffmpeg. The other tests need neither.

    python -B tools/blender/check_broadcast.py [replay.json ...]

It makes films from small made-up drives and frames, reads them back and tries what has to
fail. It also draws the pictures of many drives, and of the given exports, with both sets of
fonts and looks for text that overlaps or leaves its place. It needs no Blender and writes to
a temporary directory only.
"""

import io
import json
import os
import resource
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest import mock

from PIL import Image, ImageChops, ImageDraw, ImageStat

import artwork
import broadcast
import canvas
import layout
import replay as replays
import sequence
import telemetry
from documents import document, encoded, run

SCRIPT = Path(__file__).with_name("broadcast.py")
ODD_NAME = "a {b} #1 %03d ü;$(x):y"
LONG = ("W" * 16, "M.M-M_M+M MMMMMM")
BITS = 7


def main(paths):
    with tempfile.TemporaryDirectory() as name, ThreadPoolExecutor(3) as pool:
        directory = Path(name).resolve()
        jobs = [
            pool.submit(check_circuit, directory / "circuit"),
            pool.submit(check_unverified, directory / "unverified"),
            pool.submit(check_failures, directory / "failures"),
        ]
        for job in jobs:
            job.result()
    print("check_broadcast: the films are complete and the failures are reported", flush=True)
    missing = {kind: ("/absent.ttc", "Bold") for kind in canvas._MACOS}
    with mock.patch.object(canvas, "_MACOS", missing):
        assert "built in" in canvas.Fonts().name
    recordings = [*made_up(), *(telemetry.parse(Path(path).read_bytes()) for path in paths)]
    for fonts in (canvas.Fonts(), canvas.Fonts(builtin=True)):
        # Numbers of one form have one width, whatever their digits are.
        pen = canvas.Canvas(Image.new("RGB", (400, 100)), fonts)
        assert pen.number_length("11.111", 46) == pen.number_length("08.888", 46)
        count = sum(check_pictures(recording, fonts) for recording in recordings)
        print(f"check_broadcast: {count} pictures with {fonts.name}", flush=True)
    print("check_broadcast: everything is as it should be", flush=True)


# Films


def make_frames(directory, export, manifest=True):
    """Images that say in black and white which drive and which frame they are."""
    replay, digests = replays.parse(export), []
    for index in range(2):
        (directory / f"frames_{index + 1}").mkdir(parents=True)
        digests.append([])
        for frame in range(1, replay.last_frame + 1):
            image = Image.new("RGB", (960, 1080), "#606060")
            draw = ImageDraw.Draw(image)
            for bit in range(BITS + 1):
                value = index if bit == BITS else frame >> bit & 1
                left = 120 * bit
                draw.rectangle((left, 400, left + 119, 519), "white" if value else "black")
            file = io.BytesIO()
            image.save(file, "PNG", compress_level=1)
            (directory / sequence.name(index, frame)).write_bytes(file.getvalue())
            digests[index].append(sequence.digest(file.getvalue()))
    if manifest:
        sequence.write_manifest(directory, replay.sha256, digests)


def make(directory, runs, closed, manifest=True):
    directory.mkdir()
    export = directory / "replay.json"
    export.write_bytes(encoded(document(closed, runs)))
    make_frames(directory / "lap", export.read_bytes(), manifest)
    return telemetry.parse(export.read_bytes())


def run_script(directory, output, *options, limit=None, path=None):
    return subprocess.run(
        [sys.executable, "-B", str(SCRIPT), str(directory / "replay.json"), str(directory / "lap")]
        + [str(directory / output), *options],
        capture_output=True,
        text=True,
        preexec_fn=limit,
        cwd=directory,
        env=os.environ | ({"PATH": path} if path else {}),
    )


def check_circuit(directory):
    # The first one ends 7 ms after a frame, and the gates are passed between frames.
    runs = [
        run(True, "finish", 1007, 60.0, [241, 502, 755]),
        run(True, "exit", 633, 55.0, [243, 501], kind="changing_speed"),
    ]
    for item in runs:
        item["samples"]["speed"] = [15.0] * len(item["samples"]["speed"])
    recording = make(directory, runs, True)
    result = run_script(directory, ODD_NAME, "--names", *LONG, "--steering", "1", "200")
    assert result.returncode == 0, result.stderr
    assert "request at 200 ms, takes effect at 300 ms" in result.stdout, result.stdout
    assert not result.stderr, result.stderr
    check_film(directory / ODD_NAME, recording, 100)


def check_unverified(directory):
    runs = [run(False, "finish", 400, 5.0), run(False, "finish", 400, 5.0)]
    for item in runs:
        item["delay_ms"] = 0
        item["controls"]["applied_curvature"] = item["controls"]["requested_curvature"]
    recording = make(directory, runs, False, manifest=False)
    refused = run_script(directory, "show")
    assert refused.returncode == 1 and "--unverified-frames" in refused.stderr, refused.stderr
    assert not (directory / "show").exists()
    # A relative place for ffmpeg, which leads nowhere from the output.
    (directory / "bin").mkdir()
    (directory / "bin" / "ffmpeg").symlink_to(os.path.abspath(shutil.which("ffmpeg")))
    result = run_script(directory, "show", "--unverified-frames", path="bin")
    assert result.returncode == 0 and "warning" in result.stderr, result.stderr
    assert "No steering replay" in result.stdout, result.stdout
    check_film(directory / "show", recording, None)


def check_film(output, recording, delay_ms):
    """Reads the movie back and compares every frame with what has to be there."""
    movie, last = output / broadcast.MOVIE, recording.replay.last_frame
    stills = set(broadcast.STILLS)
    if delay_ms is None:
        stills.remove("still_steering.png")
    assert {path.name for path in output.iterdir()} == stills | {broadcast.MOVIE}
    for still in stills:
        with Image.open(output / still) as image:
            assert image.size == (1920, 1080) and image.format == "PNG", still

    fields = "codec_name,width,height,pix_fmt,r_frame_rate,avg_frame_rate,nb_read_frames"
    fields += ",color_range,color_space,color_transfer,color_primaries,sample_aspect_ratio"
    probe = subprocess.run(
        ["ffprobe", "-v", "error", "-count_frames", "-show_entries", f"stream={fields}"]
        + ["-of", "json", str(movie)],
        capture_output=True,
        check=True,
    )
    (stream,) = json.loads(probe.stdout)["streams"]  # One, so there is no sound.
    count = broadcast.OPENING + last + broadcast.LAP_END + broadcast.RESULTS
    steering = 0
    if delay_ms is not None:
        steering = delay_ms + 1 + broadcast.STEERING_START + broadcast.STEERING_END
    expected = {
        "codec_name": "h264",
        "width": 1920,
        "height": 1080,
        "pix_fmt": "yuv420p",
        "r_frame_rate": "50/1",
        "avg_frame_rate": "50/1",
        "nb_read_frames": str(count + steering),
        "color_range": "tv",
        "color_space": "bt709",
        "color_transfer": "bt709",
        "color_primaries": "bt709",
    }
    assert stream.get("sample_aspect_ratio", "1:1") in ("1:1", "N/A"), stream
    assert {name: stream.get(name) for name in expected} == expected, stream
    data = movie.read_bytes()
    assert data.index(b"moov") < data.index(b"mdat"), "the movie cannot start before it is loaded"

    # The bars in the middle of each camera's image, of every frame of the film.
    bars = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(movie), "-vf"]
        + ["crop=1920:40:0:440,scale=192:4:flags=area,format=gray", "-f", "rawvideo", "-"],
        capture_output=True,
        check=True,
    ).stdout
    shown = [read_bars(bars[i : i + 192 * 4]) for i in range(0, len(bars), 192 * 4)]
    first = [(1, 1)] * broadcast.OPENING
    lap = [(frame, frame) for frame in range(1, last + 1)]
    end = [(last, last)] * broadcast.LAP_END
    assert shown[: len(first + lap + end)] == first + lap + end, shown

    # The first and the last picture, back in the colors that a player shows.
    for still, options in ((broadcast.STILLS[0], []), (broadcast.STILLS[-1], ["-sseof", "-0.1"])):
        shown = subprocess.run(
            ["ffmpeg", "-v", "error", *options, "-i", str(movie), "-frames:v", "1"]
            + ["-vf", "scale=in_color_matrix=bt709:in_range=tv,format=gbrp,format=rgb24"]
            + ["-f", "rawvideo", "-"],
            capture_output=True,
            check=True,
        ).stdout
        image = Image.frombytes("RGB", (1920, 1080), shown)
        with Image.open(output / still) as wanted:
            difference = ImageStat.Stat(ImageChops.difference(image, wanted)).mean
            assert max(difference) < 1.5, (still, difference)
            if still == broadcast.STILLS[0]:
                # Another conversion shows most in the strong colors of the two tabs.
                for left in layout.DRIVERS_X:
                    place = left + 20, layout.BOTTOM + 20
                    pair = image.getpixel(place), wanted.getpixel(place)
                    assert max(abs(a - b) for a, b in zip(*pair)) <= 4, pair


def read_bars(row):
    """The frame number of both halves. The second one has to be of the second drive."""
    halves = []
    for index in range(2):
        bits = [row[96 * index + 12 * bit + 6] > 128 for bit in range(BITS + 1)]
        if bits[BITS] != bool(index):
            return None
        halves.append(sum(value << bit for bit, value in enumerate(bits[:BITS])))
    return tuple(halves)


def check_failures(directory):
    make(directory, [run(False, "exit", 100, 5.0)] * 2, False)
    frame = directory / "lap" / "frames_2" / "0003.png"
    good = frame.read_bytes()

    def fails(expected, *options, makes_output=False, limit=None):
        output = directory / "show"
        result = run_script(directory, "show", *options, limit=limit)
        assert result.returncode == 1 and expected in result.stderr, (expected, result.stderr)
        assert "Traceback" not in result.stderr and "Wrote" not in result.stdout, result.stderr
        assert output.exists() == makes_output, expected
        if makes_output:
            assert "is incomplete" in result.stderr, result.stderr
            assert not (output / broadcast.MOVIE).exists()
            output.rename(directory / f"failed {len(list(directory.iterdir()))}")

    def full_disk():
        resource.setrlimit(resource.RLIMIT_FSIZE, (150_000, 150_000))

    fails("incomplete", makes_output=True, limit=full_disk)
    with Image.open(io.BytesIO(good)) as image:
        image.putpixel((0, 0), (1, 2, 3))
        image.save(frame, "PNG")
        fails("frames_2/0003.png is not the image", "--unverified-frames")
        (directory / "lap" / sequence.MANIFEST).rename(directory / "manifest")
        # Without the manifest only what is broken can be found.
        middle = len(good) // 2
        frame.write_bytes(good[:middle] + bytes([good[middle] ^ 255]) + good[middle + 1 :])
        fails("0003.png is damaged", "--unverified-frames")
        # Only the checksum of the pixels, which Pillow does not look at.
        checksum = bytearray(good)
        checksum[-13] ^= 1
        frame.write_bytes(checksum)
        fails("0003.png is damaged, a checksum", "--unverified-frames")
        image.convert("L").save(frame, "PNG")
        fails("not an 8-bit RGB image", "--unverified-frames")
        image.resize((96, 108)).save(frame, "PNG")
        fails("96x108", "--unverified-frames")
    frame.unlink()
    fails("lacks 1 of its", "--unverified-frames")


# Pictures


def made_up():
    """Every pair of outcomes on both kinds of course, and requests of every size."""
    ends = {"finish": 14007, "exit": 12345, "timeout": 15000}
    for closed in (False, True):
        for a in ends:
            for b in ends:
                passed = [3766, 6869, 10069] if closed else []
                runs = [
                    run(closed, a, ends[a], 1.0, passed),
                    run(closed, b, ends[b], 1.0, passed[: 3 if b == "finish" else 2]),
                ]
                yield telemetry.parse(encoded(document(closed, runs)))
    for request in (1.7e308, -1.7e308, 1.0, 5e-324, -1e-9, -99.99999):
        item = run(False, "timeout", 15000, 0.0, kind="changing_speed")
        count, late = len(item["controls"]["applied_curvature"]), 20
        applied = max(-0.25, min(0.25, request))
        item["delay_ms"] = 200
        item["controls"]["requested_curvature"] = [request] * count
        item["controls"]["applied_curvature"] = [0.0] * late + [applied] * (count - late)
        item["samples"]["speed"] = [0.0, 0.004, 0.0] + [20.0] * 14998
        yield telemetry.parse(encoded(document(False, [item, item])))


def check_pictures(recording, fonts):
    """Draws a selection of pictures and compares the places of all their text."""
    panels = [Image.new("RGB", (960, 1080), "#606060")] * 2
    longest = recording.longest_ms
    example = telemetry.choose(recording)
    if example is None:
        example = next(
            (
                telemetry.Example(drive, tick * 10)
                for drive in recording.drives
                for tick in range(len(drive.requested))
                if telemetry.is_eligible(drive, tick * 10)
            ),
            None,
        )
    count = 0
    with recorded() as log:
        pictures = artwork.Artwork(recording, LONG, fonts)
        bands = [place for size, place in log if size[1] == layout.HEIGHT]
        strip = [
            (text, (left, top + layout.TOP, right, bottom + layout.TOP))
            for size, (text, (left, top, right, bottom)) in log
            if size[1] != layout.HEIGHT
        ]
        for time_ms, intro in [
            (0, 1.0),
            *((time, 0.0) for time in range(0, longest, 1500)),
            (longest, 0.0),
        ]:
            log.clear()
            image = pictures.lap(panels, time_ms, intro)
            places = bands + [place for _, place in log] + (strip if intro else [])
            check_places(places, fonts)
            for text, (_, top, _, bottom) in places:
                assert bottom <= layout.INTRO or top >= layout.BOTTOM, f"{text} is on the road"
            # What the bands do not cover is what the camera saw.
            assert image.getpixel((480, 540)) == image.getpixel((1440, 540)) == (96, 96, 96)
            count += 1
        log.clear()
        pictures.results()
        check_places([place for _, place in log], fonts)
        count += 1
        if example:
            log.clear()
            steering = artwork.SteeringArtwork(pictures, example)
            background = [place for _, place in log]
            for waited_ms in (0, 5, example.drive.run.delay_ms):
                log.clear()
                steering.step(waited_ms)
                places = background + [place for _, place in log]
                check_places(places, fonts)
                texts = [text for text, _ in places]
                assert example.progress(waited_ms) in texts, texts
                # A line that is not drawn as it was asked for has to say so.
                for part, wanted in (
                    ("the most that this plan draws. Its line shows 0.25 1/m", True),
                    ("This request, drawn at 0.25 1/m", True),
                    ("Where this request steers", False),
                ):
                    is_there = any(part in text for text in texts)
                    assert is_there == (wanted == example.is_beyond_drawing), (part, texts)
                assert telemetry.curvature_text(example.requested) in texts, texts
                count += 1
    return count


class recorded:
    """Notes the size of the image, the text and the box around it for all text that is drawn."""

    def __enter__(self):
        log, parts = [], []
        draw = ImageDraw.ImageDraw.text

        def noted(self, xy, text, fill, font, anchor, stroke_width=0):
            if text.strip():
                box = self.textbbox(xy, text, font, anchor, stroke_width=stroke_width)
                parts.append((text, box))
                assert font.getmask(text[0]).getbbox(), f"nothing to see of {text}"
            draw(self, xy, text, fill, font, anchor, stroke_width=stroke_width)

        def whole(method):
            # One text or number, although a number is drawn digit by digit.
            def call(self, *arguments, **options):
                parts.clear()
                result = method(self, *arguments, **options)
                if parts:
                    lefts, tops, rights, bottoms = zip(*(box for _, box in parts))
                    box = min(lefts), min(tops), max(rights), max(bottoms)
                    log.append((self.image.size, ("".join(text for text, _ in parts), box)))
                return result

            return call

        self._patches = [
            mock.patch.object(ImageDraw.ImageDraw, "text", noted),
            mock.patch.object(canvas.Canvas, "text", whole(canvas.Canvas.text)),
            mock.patch.object(canvas.Canvas, "number", whole(canvas.Canvas.number)),
        ]
        for patch in self._patches:
            patch.start()
        return log

    def __exit__(self, *_):
        for patch in self._patches:
            patch.stop()


def check_places(places, fonts):
    kinds = ("bold", "medium", "digits")
    unknown = {bytes(fonts.get(kind, 40)[0].getmask("\uffff")) for kind in kinds}
    for i, (text, box) in enumerate(places):
        left, top, right, bottom = box
        assert 0 <= left < right <= layout.WIDTH and 0 <= top < bottom <= layout.HEIGHT, (text, box)
        for char in set(text) - {" "}:
            assert all(bytes(fonts.get(kind, 40)[0].getmask(char)) not in unknown for kind in kinds)
        for other, (a, b, c, d) in places[:i]:
            apart = right <= a or c <= left or bottom <= b or d <= top
            assert apart, f"{text!r} at {box} overlaps {other!r} at {(a, b, c, d)}"


if __name__ == "__main__":
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    main(sys.argv[1:])
