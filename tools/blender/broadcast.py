"""Turns an export and the frames that `render.py --sequences` made of it into a film.

It needs Pillow and ffmpeg, and neither Blender nor UnitLap. README.md beside this file
says how to run it.
"""

import argparse
import io
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import framing
import layout
import replay as replays
import sequence
import telemetry

FAILURE = 1
MOVIE = "broadcast.mp4"
# The movie has this name until it is complete and has been read back.
PARTIAL = "incomplete.mp4"
STILLS = ("still_opening.png", "still_lap.png", "still_steering.png", "still_results.png")

# Lengths in frames, 50 for each second. The lap and the wait for the request come from
# the export, with 20 ms and 1 ms for each frame.
OPENING = 175
OPENING_SLIDE = 15  # the end of it, in which the strip below the clock goes away
LAP_END = 75
STEERING_START = 100
STEERING_END = 150
RESULTS = 500

NAMES = ("Drive 1", "Drive 2")
NAME = re.compile(r"[A-Za-z0-9 .+_-]{1,16}")


def main(arguments=None):
    parser = _parser()
    options = parser.parse_args(_protected(sys.argv[1:] if arguments is None else arguments))
    output = Path(options.output)
    try:
        if os.path.lexists(output):
            raise FileExistsError(f"{output} already exists, and nothing is overwritten")
        recording = telemetry.parse(Path(options.replay).read_bytes())
    except replays.BadReplay as error:
        return _fail(f"cannot use {options.replay}: {error}")
    except OSError as error:
        return _fail(error)
    try:
        if options.steering is None:
            example = telemetry.choose(recording)
        else:
            example = telemetry.pick(recording, *options.steering)
    except telemetry.NoExample as error:
        parser.error(f"--steering: {error}")
    try:
        ffmpeg = _find_ffmpeg()
        show = _show(recording, options.names, example)
        frames = sequence.Sequence(
            Path(options.frames), recording.replay, options.unverified_frames
        )
        if not frames.is_verified:
            print(
                f"broadcast: warning: these frames have no {sequence.MANIFEST}. Nothing can show "
                "whether they belong to this export or were changed",
                file=sys.stderr,
                flush=True,
            )
        # All of them now, so that a wrong one is found before anything is written.
        for index in range(len(recording.drives)):
            for frame in range(1, frames.length + 1):
                frames.read(index, frame)
        # Fails too if something has appeared there by now, also a link that leads nowhere.
        output.mkdir()
    except (ImportError, RuntimeError, OSError, ValueError) as error:
        return _fail(error)
    try:
        directory = output.resolve(strict=True)
        length = film(show, frames, ffmpeg, directory)
    except BaseException as error:
        _fail(f"{type(error).__name__}: {error}\nbroadcast: the output in {output} is incomplete")
        if isinstance(error, (RuntimeError, OSError, ValueError)):
            return FAILURE
        raise
    print(summary(recording, example, show.artwork.fonts.name), flush=True)
    print(f"Wrote {output / MOVIE}, {length / replays.FPS:.2f} s, and stills beside it", flush=True)
    return 0


def _parser():
    parser = argparse.ArgumentParser(
        prog="broadcast.py",
        description="Makes a silent film of two exported drives from their rendered frames.",
        allow_abbrev=False,
    )
    parser.add_argument("replay", help="the JSON that render.py was given")
    parser.add_argument("frames", help="the directory that render.py --sequences made")
    parser.add_argument("output", help="a directory that does not exist yet")
    parser.add_argument(
        "--names",
        nargs=2,
        type=_name,
        default=NAMES,
        metavar=("FIRST", "SECOND"),
        help="names of the drivers, up to 16 letters, digits, spaces and . + _ - each",
    )
    parser.add_argument(
        "--steering",
        nargs=2,
        type=_number,
        metavar=("DRIVE", "MS"),
        help="show the steering request that drive 1 or 2 made at this time (default: chosen)",
    )
    parser.add_argument(
        "--unverified-frames",
        action="store_true",
        help=f"accept frames of an older render.py, which wrote no {sequence.MANIFEST}",
    )
    return parser


def _protected(arguments):
    """Keeps argparse from taking a name like -h for an option. `_name` drops the space.

    The two values after --names are names, whatever they look like. All others stay.
    """
    result, names = [], 0
    for argument in arguments:
        result.append(f" {argument}" if names else argument)
        if names:
            names -= 1
        elif argument == "--names" and "--" not in result:
            names = 2
    return result


def _name(text):
    name = text.strip(" ")
    if not NAME.fullmatch(name) or not re.search("[A-Za-z0-9]", name):
        raise argparse.ArgumentTypeError(
            f"{name!a} is not a name of 1 to 16 letters without accents, digits, spaces and "
            ". + _ - with at least one letter or digit"
        )
    return name


def _number(text):
    if not (text.isascii() and text.isdigit() and len(text) < 10):
        raise argparse.ArgumentTypeError(f"{text!a} is not a whole number from 0 on")
    return int(text)


def _fail(message):
    print(f"broadcast: {message}", file=sys.stderr, flush=True)
    return FAILURE


def _find_ffmpeg():
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError("this needs ffmpeg, and there is none on the PATH")
    # An entry of the PATH can be relative, and the encoder works in another directory.
    ffmpeg = os.path.abspath(ffmpeg)
    result = subprocess.run(
        [ffmpeg, "-hide_banner", "-encoders"], stdin=subprocess.DEVNULL, capture_output=True
    )
    if result.returncode or b" libx264 " not in result.stdout:
        raise RuntimeError(f"{ffmpeg} has no libx264, which this needs for H.264")
    return ffmpeg


class Show:
    """The order of the film. The arguments draw its pictures."""

    def __init__(self, recording, example, artwork, steering):
        self.recording = recording
        self.artwork = artwork
        self.steering = steering
        self.delay_ms = example.drive.run.delay_ms if example else 0
        # Drawn before anything is written, so that what cannot be drawn is found early.
        self.results = artwork.results()

    def pictures(self, frames):
        """Every picture in order, as (image, how many frames it stays, name of a still)."""
        opening, lap, steering, results = STILLS
        clock, last = self.recording.clock, frames.length
        panels = _panels(frames, 1)
        yield self.artwork.lap(panels, 0, 1.0), OPENING - OPENING_SLIDE, opening
        for step in range(1, OPENING_SLIDE + 1):
            yield self.artwork.lap(panels, 0, 1 - (step / OPENING_SLIDE) ** 2), 1, None
        for frame in range(1, last + 1):
            image = self.artwork.lap(_panels(frames, frame), clock(frame))
            yield image, 1, lap if frame == (last + 1) // 2 else None
        yield image, LAP_END, None
        if self.steering:
            for waited_ms in range(self.delay_ms + 1):
                hold = 1
                if waited_ms == 0:
                    hold += STEERING_START
                if waited_ms == self.delay_ms:
                    hold += STEERING_END
                still = steering if waited_ms == self.delay_ms // 2 else None
                yield self.steering.step(waited_ms), hold, still
        yield self.results, RESULTS, results


def _show(recording, names, example):
    try:
        import artwork
        import canvas
    except ImportError as error:
        raise ImportError(f"this needs the package Pillow: {error}") from None
    pictures = artwork.Artwork(recording, names, canvas.Fonts())
    steering = example and artwork.SteeringArtwork(pictures, example)
    return Show(recording, example, pictures, steering)


def _panels(frames, frame):
    return [_decoded(frames.read(i, frame), sequence.name(i, frame)) for i in range(2)]


def _decoded(data, label):
    """The pixels of a frame. Also finds damage in the middle of a file."""
    from PIL import Image

    try:
        with Image.open(io.BytesIO(data), formats=["PNG"]) as image:
            if image.size != framing.PANEL or image.mode != "RGB":
                raise ValueError(f"it is {image.size} {image.mode} and not {framing.PANEL} RGB")
            image.load()
            return image
    except (OSError, SyntaxError, ValueError, Image.DecompressionBombError) as error:
        raise RuntimeError(f"{label} cannot be read: {error}") from None


def film(show, frames, ffmpeg, directory):
    """Writes the movie and the stills into an empty directory. Returns the movie's length."""
    _check_links(directory)
    count = 0
    with Encoder(ffmpeg, directory) as encoder:
        for image, hold, still in show.pictures(frames):
            if still:
                with open(directory / still, "xb") as file:
                    image.save(file, "PNG")
            data = image.tobytes()
            for _ in range(hold):
                encoder.write(data)
            count += hold
    check_movie(ffmpeg, directory, count)
    sequence.publish(directory / PARTIAL, directory / MOVIE)
    return count


def _check_links(directory):
    """Finds out before the work whether the movie can get its name without replacing a file."""
    one, other = directory / "links.part", directory / "links"
    one.touch(exist_ok=False)
    try:
        os.link(one, other)
    except OSError as error:
        raise RuntimeError(
            f"the file system of the output has no hard links ({error.strerror}), which the movie "
            "needs to get its name safely. Use a directory on another one, like APFS"
        ) from None
    finally:
        one.unlink()
    other.unlink()


class Encoder:
    """An ffmpeg that takes the raw frames one by one and writes the movie."""

    def __init__(self, ffmpeg, directory):
        # Its working directory is the output and the name is fixed, so ffmpeg never gets to
        # see a path that it could take for something else.
        self._messages = tempfile.TemporaryFile()
        size = f"{layout.WIDTH}x{layout.HEIGHT}"
        colors = "range=tv:colorspace=bt709:color_primaries=bt709:color_trc=bt709"
        command = [ffmpeg, "-hide_banner", "-loglevel", "error", "-nostats", "-n"]
        command += ["-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", size]
        command += ["-framerate", str(replays.FPS), "-i", "pipe:0", "-map", "0:v", "-an"]
        command += [
            "-vf",
            f"scale=out_color_matrix=bt709:out_range=tv,format=yuv420p,setparams={colors}",
        ]
        command += ["-c:v", "libx264", "-preset", "medium", "-crf", "16"]
        command += ["-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709"]
        command += ["-color_range", "tv", "-movflags", "+faststart", "-f", "mp4", PARTIAL]
        try:
            self._process = subprocess.Popen(
                command,
                cwd=directory,
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=self._messages,
            )
        except BaseException:
            self._messages.close()
            raise

    def write(self, data):
        try:
            self._process.stdin.write(data)
        except BrokenPipeError:
            self._finish()
            raise RuntimeError("ffmpeg stopped before the end of the film") from None

    def __enter__(self):
        return self

    def __exit__(self, kind, error, trace):
        try:
            if kind is None:
                self._finish()
            elif self._process.poll() is None:
                self._process.kill()
        finally:
            # Waits in any case, so that nothing still writes to the output afterwards.
            try:
                self._process.stdin.close()
            except OSError:
                pass
            self._process.wait()
            self._messages.close()

    def _finish(self):
        """Lets ffmpeg complete the file and fails with its own message if it cannot."""
        try:
            self._process.stdin.close()
        except BrokenPipeError:
            pass
        if status := self._process.wait():
            self._messages.seek(0)
            message = self._messages.read().decode(errors="replace").strip()
            raise RuntimeError(f"ffmpeg failed with status {status}: {message[-2000:]}")


def check_movie(ffmpeg, directory, count):
    """Reads the whole movie back. A disk that was full or a wrong length is found here."""
    result = subprocess.run(
        [ffmpeg, "-hide_banner", "-loglevel", "error", "-xerror", "-i", PARTIAL]
        + ["-map", "0", "-f", "framemd5", "-"],
        cwd=directory,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        errors="replace",
    )
    if result.returncode or result.stderr.strip():
        raise RuntimeError(f"the movie cannot be read back: {result.stderr.strip()[-2000:]}")
    found = sum(1 for line in result.stdout.splitlines() if line and not line.startswith("#"))
    if found != count:
        raise RuntimeError(f"the movie has {found} frames and not {count}")


def summary(recording, example, fonts):
    """What the film shows, for the console."""
    lines = [f"Text in {fonts}"]
    for drive in recording.drives:
        run = drive.run
        lines.append(f"Drive {drive.number}: {run.outcome} at {run.elapsed_ms} ms")
    if example is None:
        lines.append("No steering replay, because no request is clear enough to show")
    else:
        lines.append(
            f"Steering replay: drive {example.drive.number}, request at {example.request_ms} ms, "
            f"takes effect at {example.applied_ms} ms"
        )
    return "\n".join(lines)


if __name__ == "__main__":
    sys.exit(main())
