"""Turns the JSON of `examples/export` into two animated Blender scenes and images of them.

Run it with a Python that has the `bpy` package. README.md beside this file says how.
"""

import sys

if __name__ == "__main__" and "bpy" in sys.modules:
    # Inside Blender. Going on would throw away the file that is open there.
    raise RuntimeError("run this with Python in a process of its own, not inside Blender")

import argparse
import os
import struct
from pathlib import Path

import framing
import replay as replays

FAILURE = 1
BLENDER = (4, 5)
COLORS = ("cyan", "orange")


def main(arguments=None):
    parser = _parser()
    options = parser.parse_args(arguments)
    output = Path(options.output)
    try:
        if os.path.lexists(output):
            raise FileExistsError(f"{output} already exists, and nothing is overwritten")
        replay = replays.read(options.replay)
    except replays.BadReplay as error:
        return _fail(f"cannot use {options.replay}: {error}")
    except OSError as error:
        return _fail(error)
    middle = (replay.last_frame + 1) // 2
    frame = middle if options.frame is None else options.frame
    if frame > replay.last_frame:
        parser.error(f"--frame {frame} is after the last frame, {replay.last_frame}")
    try:
        _check_blender()
        # Fails too if something has appeared there by now, also a link that leads nowhere.
        output.mkdir()
    except (ImportError, RuntimeError, OSError) as error:
        return _fail(error)
    try:
        draw(replay, output.resolve(strict=True), frame, options.sequences)
    except BaseException as error:
        _fail(f"{type(error).__name__}: {error}\nrender: the output in {output} is incomplete")
        if isinstance(error, (RuntimeError, OSError)):
            return FAILURE
        raise
    print(summary(replay), flush=True)
    print(f"Wrote {output}, with previews of frame {frame}", flush=True)
    return 0


def _parser():
    parser = argparse.ArgumentParser(
        prog="render.py",
        description="Builds one animated Blender scene for each of two exported drives.",
        allow_abbrev=False,
    )
    parser.add_argument("replay", help="the JSON that examples/export printed")
    parser.add_argument("output", help="a directory that does not exist yet")
    parser.add_argument(
        "--frame",
        type=_frame,
        metavar="N",
        help="frame of both previews, from 1 (default: the middle one)",
    )
    parser.add_argument(
        "--sequences",
        action="store_true",
        help="also render every frame of both drives, which takes long",
    )
    return parser


def _frame(text):
    if not (text.isascii() and text.isdigit() and len(text) < 10 and int(text) > 0):
        raise argparse.ArgumentTypeError(f"{text!r} is not a frame number from 1 on")
    return int(text)


def _fail(message):
    print(f"render: {message}", file=sys.stderr, flush=True)
    return FAILURE


def _check_blender():
    try:
        import bpy
    except ImportError as error:
        raise ImportError(f"this needs Python 3.11 with the bpy package 4.5: {error}") from None
    if bpy.app.version[:2] != BLENDER:
        raise RuntimeError(f"this needs Blender 4.5 and not {bpy.app.version_string}")
    if not (bpy.app.module and bpy.app.background):
        raise RuntimeError("this needs the bpy package and not a running Blender")


def draw(replay, directory, frame, sequences=False):
    """Writes the scenes and the images into an empty directory."""
    import bpy

    import scene

    drives = range(len(replay.runs))
    for index in drives:
        scene.build(replay, index)
        bpy.context.scene.frame_set(frame)
        path = scene_path(directory, index)
        _finished(
            bpy.ops.wm.save_as_mainfile(filepath=str(path), check_existing=False, compress=True),
            path,
        )
    # The images come from the saved files, so they show what is in them. Opening them is also
    # the only check on the disk: Blender calls a scene saved even if its end did not fit.
    for index in drives:
        _open(directory, index)
        render_image(directory, f"preview_{index + 1}.png", frame)
    for index in drives if sequences else ():
        _open(directory, index)
        for number in range(1, replay.last_frame + 1):
            render_image(directory, f"frames_{index + 1}/{number:04}.png", number)
        print(f"Rendered all {replay.last_frame} frames of drive {index + 1}", flush=True)


def scene_path(directory, index):
    return directory / f"drive_{index + 1}.blend"


def _open(directory, index):
    import bpy

    path = scene_path(directory, index)
    _finished(bpy.ops.wm.open_mainfile(filepath=str(path), use_scripts=False), path)


def render_image(directory, name, frame):
    """Renders a frame of the open scene to a file beside it."""
    import bpy

    scene = bpy.context.scene
    scene.frame_set(frame)
    # Relative, because Blender would replace braces in a full path.
    scene.render.filepath = f"//{name}"
    path = directory / name
    _finished(bpy.ops.render.render(write_still=True), path)
    check_image(path)


def _finished(result, path):
    if result != {"FINISHED"}:
        raise RuntimeError(f"Blender did not finish {path.name}")


def check_image(path):
    """Fails unless a file is a whole PNG of the right size. Blender may not say so itself."""
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n" or data[12:16] != b"IHDR" or data[-8:-4] != b"IEND":
        raise RuntimeError(f"{path.name} is not a complete PNG")
    size = struct.unpack(">II", data[16:24])
    if size != framing.PANEL:
        raise RuntimeError(f"{path.name} has {size[0]}x{size[1]} pixels and not {framing.PANEL}")


def summary(replay):
    """The recorded results and what the frames make of them."""
    endings = {
        "finish": "finished",
        "exit": "left the road (exit)",
        "timeout": "neither finished nor left the road (timeout)",
    }
    lines = []
    for number, (run, color) in enumerate(zip(replay.runs, COLORS), 1):
        end = run.events[-1]
        lines.append(
            f"Drive {number} ({color}, {run.type}, {run.delay_ms} ms delay) "
            f"{endings[run.outcome]} at {run.elapsed_ms} ms, frame {end.frame}"
        )
        for event in run.checkpoints:
            lines.append(f"  {event.name} at {event.time_ms} ms, frame {event.frame}")
        if end.frame < replay.last_frame:
            lines.append(f"  held where it ended through frame {replay.last_frame}")
    seconds = replay.last_frame / replays.FPS
    lines.append(
        f"{replay.last_frame} frames at {replays.FPS} per second, {seconds:.2f} s of video"
    )
    longest = max(run.elapsed_ms for run in replay.runs)
    if rest := longest % replays.FRAME_MS:
        lines.append(f"The last frame shows {longest} ms, only {rest} ms after the one before it")
    return "\n".join(lines)


if __name__ == "__main__":
    sys.exit(main())
