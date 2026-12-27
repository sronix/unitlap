"""Checks the renderer with a real Blender. It is not one of the tests that need nothing.

    python -B tools/blender/check_blender.py [replay.json ...]

It runs `render.py` on small made-up drives and on the given exports, moves the output,
opens the saved scenes and compares every frame with the export. It takes a Python with
the `bpy` package and writes to a temporary directory only.
"""

import math
import os
import resource
import subprocess
import sys
import tempfile
from pathlib import Path

import bpy
import numpy

import framing
import render
import replay as replays
import sequence
from documents import document, encoded, run

SCRIPT = Path(__file__).with_name("render.py")
METRES, RADIANS = 0.00002, 0.00001
# Blender replaces some of these in the paths it is given.
ODD_NAME = "a {b} #1 ü"


def main(paths):
    with tempfile.TemporaryDirectory() as name:
        directory = Path(name).resolve()
        short = [run(False, "exit", 45, 20.0), run(False, "finish", 33, 5.0, kind="changing_speed")]
        apart = [
            run(True, "timeout", 15000, 0.1),
            run(True, "finish", 5015, 13.0, [1000, 2000, 3001]),
        ]
        for label, content, options in (
            ("short", document(runs=short), ["--sequences", "--frame", "2"]),
            ("apart", document(True, apart), []),
        ):
            path = directory / f"{label}.json"
            path.write_bytes(encoded(content))
            check(path, directory / label, options)
        check_full_disk(directory / "short.json", directory / "cut off")
        for i, path in enumerate(paths):
            check(Path(path), directory / f"given {i}", [])
    print("check_blender: everything is as it should be", flush=True)


def check(path, directory, options):
    replay = replays.read(path)
    directory.mkdir()
    output, moved = directory / ODD_NAME, directory / "moved"
    result = subprocess.run(
        [sys.executable, "-B", str(SCRIPT), str(path), str(output), *options],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert render.summary(replay) in result.stdout
    images = {"preview_1.png", "preview_2.png"}
    if "--sequences" in options:
        images |= {
            f"frames_{i}/{frame:04}.png"
            for i in (1, 2)
            for frame in range(1, replay.last_frame + 1)
        }
        check_manifest(replay, output)
    files = {str(file.relative_to(output)) for file in output.rglob("*") if file.is_file()}
    manifest = {sequence.MANIFEST} if "--sequences" in options else set()
    assert files == images | manifest | {"drive_1.blend", "drive_2.blend"}, files
    for image in images:
        render.check_image(output / image)
        data = (output / image).read_bytes()
        assert b"tEXt" not in data and b"iTXt" not in data and b"zTXt" not in data, image
    output.rename(moved)
    for index in range(2):
        closest = check_scene(replay, index, moved)
        print(
            f"check_blender: {path.name}, drive {index + 1}: {replay.last_frame} frames, at least "
            f"{closest:.1%} of the image between the vehicle and its border",
            flush=True,
        )


def check_manifest(replay, output):
    """The manifest has to fit the export and every frame that Blender wrote."""
    frames = sequence.Sequence(output, replay)
    assert frames.is_verified
    for index in range(2):
        for frame in range(1, replay.last_frame + 1):
            frames.read(index, frame)


def check_full_disk(path, output):
    """A file that does not fit has to be a failure, although Blender calls it saved."""

    def limit():
        resource.setrlimit(resource.RLIMIT_FSIZE, (500_000, 500_000))

    command = [sys.executable, "-B", str(SCRIPT), str(path), str(output)]
    result = subprocess.run(command, capture_output=True, text=True, preexec_fn=limit)
    assert result.returncode == 1, result.returncode
    assert "is incomplete" in result.stderr and "Wrote" not in result.stdout, result.stderr
    assert (output / "drive_1.blend").exists()


def check_scene(replay, index, directory):
    """Opens a saved scene, compares it with the export and renders a frame as it is."""
    drive, last = replay.runs[index], replay.last_frame
    path = render.scene_path(directory, index)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.open_mainfile(filepath=str(path), use_scripts=False)
    scene = bpy.context.scene
    assert (scene.frame_start, scene.frame_end) == (1, last)
    assert (scene.render.fps, scene.render.fps_base) == (50, 1.0)
    assert not scene.render.use_motion_blur
    assert scene.render.filepath == f"//frames_{index + 1}/####.png"
    for kind in ("images", "libraries", "texts", "sounds", "movieclips", "fonts", "cache_files"):
        assert not getattr(bpy.data, kind), f"the scene has {kind}"
    markers = sorted((marker.frame, marker.name) for marker in scene.timeline_markers)
    assert markers == sorted((event.frame, event.label) for event in drive.events), markers
    home = os.path.expanduser("~").encode()
    for screen in bpy.data.screens:
        for space in (space for area in screen.areas for space in area.spaces):
            assert space.type != "FILE_BROWSER" or home not in bytes(space.params.directory)

    pods = [name for name in ("Cyan 01", "Orange 02") if name in bpy.data.objects]
    assert len(pods) == 1 and pods[0] == ("Cyan 01", "Orange 02")[index], pods
    vehicle, camera = bpy.data.objects[pods[0]], scene.camera
    for item in (vehicle, camera):
        assert not item.animation_data.drivers
        for curve in item.animation_data.action.fcurves:
            assert [key.co[0] for key in curve.keyframe_points] == list(range(1, last + 1))
            assert {key.interpolation for key in curve.keyframe_points} == {"LINEAR"}
    vertices = check_vehicle(vehicle, replay.disk_radius)
    check_contact("Reflectors", "Rail posts")
    check_contact("Timing lamps", "Timing lamp posts")

    view = camera.calc_matrix_camera(
        bpy.context.evaluated_depsgraph_get(),
        x=scene.render.resolution_x,
        y=scene.render.resolution_y,
    )
    closest = 1.0
    # Backwards, because a scene that was only right when played would pass otherwise.
    for frame in (1, last, *range(last, 0, -1)):
        scene.frame_set(frame)
        pose = drive.pose(frame)
        place, turn = vehicle.matrix_world, vehicle.matrix_world.to_3x3()
        assert math.dist(place.translation, (pose.x, pose.y, 0.0)) <= METRES, frame
        assert abs(vehicle.rotation_euler.z - pose.heading) <= RADIANS, frame
        shown = math.atan2(turn[1][0], turn[0][0])
        assert abs(math.remainder(shown - pose.heading, math.tau)) <= RADIANS, frame
        looking_at = framing.targets(replay, frame)[index]
        eye = camera.matrix_world.translation
        down = camera.matrix_world.to_3x3().col[2]
        ground = eye - down * (eye.z / down.z)
        assert math.dist(ground[:2], looking_at) <= 2 * METRES, frame
        assert math.dist(camera.matrix_world.to_euler(), (framing.TILT, 0.0, 0.0)) <= RADIANS, frame
        # What the real camera makes of every vertex: from -1 to 1 across the image.
        matrix = numpy.array(view @ camera.matrix_world.inverted() @ place)
        seen = vertices @ matrix[:2].T
        closest = min(closest, (1.0 - float(numpy.abs(seen).max())) / 2)
    assert closest >= framing.INSET, closest

    # The saved scene renders to its own folder, also after a move.
    scene.frame_start = scene.frame_end = last
    image = directory / f"frames_{index + 1}" / f"{last:04}.png"
    image.unlink(missing_ok=True)
    assert bpy.ops.render.render(animation=True) == {"FINISHED"}
    render.check_image(image)
    return closest


def check_contact(name, support):
    """Fails if one of the boxes in a mesh does not stand on a box of the other one."""

    def boxes(name):
        data = bpy.data.objects[name].data
        points = numpy.empty(3 * len(data.vertices), numpy.float32)
        data.vertices.foreach_get("co", points)
        return points.reshape(-1, 8, 3).astype(float)

    posts = boxes(support)
    for box in boxes(name):
        away = numpy.linalg.norm((posts.mean(axis=1) - box.mean(axis=0))[:, :2], axis=1)
        # Closer than half the width of a post, so there is something below the box.
        below = posts[away < 0.025]
        assert len(below), f"{name} without a post at {box.mean(axis=0)}"
        gap = box[:, 2].min() - below[:, :, 2].max()
        assert abs(gap) <= METRES, f"{name} are {gap:.4f} m above their posts"


def check_vehicle(vehicle, radius):
    """Compares the saved meshes with the disk. Returns all vertices as rows (x, y, z, 1)."""
    rows, ring = [], None
    for item in vehicle.children:
        # The stored parts. Their product with the parent's place has rounding in it.
        assert item.matrix_basis.is_identity and item.matrix_parent_inverse.is_identity, item.name
        points = numpy.empty(3 * len(item.data.vertices), numpy.float32)
        item.data.vertices.foreach_get("co", points)
        points = points.reshape(-1, 3).astype(float)
        if item.name.endswith(" ring"):
            ring = numpy.hypot(points[:, 0], points[:, 1])
        else:
            rows.append((item.name, points))
    assert abs(ring.max() - radius) <= METRES
    for name, points in rows:
        # A camera sees a high point as if it were farther north. None may hide the ring.
        reach = numpy.hypot(points[:, 0], points[:, 1]) + points[:, 2] * math.tan(framing.TILT)
        assert name.endswith("chevron") or reach.max() < ring.min(), (name, reach.max())
        assert numpy.hypot(points[:, 0], points[:, 1]).max() < radius, name
    circle = [(radius * math.cos(i / 40), radius * math.sin(i / 40), 0.012) for i in range(252)]
    points = numpy.concatenate([points for _, points in rows] + [numpy.array(circle)])
    return numpy.hstack([points, numpy.ones((len(points), 1))])


if __name__ == "__main__":
    main(sys.argv[1:])
