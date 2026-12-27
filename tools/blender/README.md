# Render an export in Blender

`render.py` turns the JSON of [`examples/export`](../../README.md#export-two-drives-for-another-program)
into two animated Blender scenes, one for each drive, and images of them. The motion, the road and the
results come from the document only. Nothing is simulated or measured again.

## Set it up

It needs Python 3.11 and Blender 4.5 LTS as the Python package `bpy`. An installed Blender is not
needed. Make the environment outside the checkout, here with [uv](https://docs.astral.sh/uv/):

```sh
uv venv --python 3.11 ~/unitlap-blender
uv pip install --only-binary :all: --python ~/unitlap-blender/bin/python bpy==4.5.18 numpy==1.26.4
```

This was tested with exactly these versions on macOS with Apple silicon, and nowhere else. Eevee, the
renderer, needs a working GPU driver. Other releases of Blender are refused.

## Make the scenes

From the root of the repository, with the `replay.json` from the README:

```sh
~/unitlap-blender/bin/python -B tools/blender/render.py replay.json lap
```

The second argument is a directory that must not exist yet, not even as a link. Nothing is ever
overwritten, and the script writes nowhere else. Blender itself may keep a small cache in its user directory.
The output has these files:

| File | Content |
| --- | --- |
| `drive_1.blend`, `drive_2.blend` | The animated scenes, in the order of the document. The first pod is cyan with one mark, the second one orange with two |
| `preview_1.png`, `preview_2.png` | Both scenes at the same frame, 960x1080 |
| `frames_1/0001.png` and so on, `frames_2/` | Every frame, only with `--sequences` |
| `frames.json` | SHA-256 digests of the export and of every frame in order, only with `--sequences` and only when all of them are done. [The broadcast](#make-a-broadcast) compares them |

- **`--frame N`** chooses the frame of the previews, counted from 1. The default is the middle one.
- **`--sequences`** renders every frame of both drives as well.

At the end it prints both results with their exact times and frames. If something goes wrong, the
reason goes to standard error and the exit status is not 0. An unusable input or option is found
before the directory is made. If a later step fails, the directory stays as it is, so that you can look
at it, and the message says that it is incomplete.

For the example in the README, on an M4 Max:

| | Time | Size |
| --- | ---: | ---: |
| Scenes and previews | 3 s | 12 MB |
| With `--sequences`, 2 × 642 frames | 4 min | 1.9 GB |

Count on 0.2 s and 1.5 MB for each image. The longest possible drive has 751 frames.

## Make a video

With the sequences there and [ffmpeg](https://ffmpeg.org) installed, this puts them side by side in a silent
1920x1080 H.264 file. It was tested with ffmpeg 8.1.

```sh
cd lap
ffmpeg -n -framerate 50 -i frames_1/%04d.png -framerate 50 -i frames_2/%04d.png \
  -filter_complex "[0:v][1:v]hstack=inputs=2,scale=out_color_matrix=bt709:out_range=tv,format=yuv420p,setparams=range=tv:colorspace=bt709:color_primaries=bt709:color_trc=bt709[v]" \
  -map "[v]" -an -c:v libx264 -preset slow -crf 16 \
  -colorspace bt709 -color_primaries bt709 -color_trc bt709 -color_range tv \
  -movflags +faststart lap.mp4
```

The example becomes 12.84 s of video with 36 MB. The images are only put next to each other, so their size,
shape and orientation stay the same. The colors are converted to BT.709 and tagged as such.

## Make a broadcast

`broadcast.py` turns the same export and the same frames into a finished silent film: names, a clock, live
speeds, splits at the checkpoints, a replay of one steering request and a board with the results. It is a step
of its own, which needs neither Blender nor a GPU nor UnitLap.

It needs Python 3.11 or newer, [Pillow](https://pillow.readthedocs.io) and an ffmpeg with libx264 on the
`PATH`. It was tested with Python 3.11, Pillow 13.0.0 and ffmpeg 8.1 on macOS with Apple silicon, and nowhere
else. An environment for it, in a directory that does not exist yet and outside the checkout:

```sh
uv venv --python 3.11 ~/unitlap-broadcast
uv pip install --only-binary :all: --python ~/unitlap-broadcast/bin/python pillow==13.0.0
```

From the root of the repository, with the `replay.json` from the README. The first command makes the frames, if they are not in
`lap` yet:

```sh
~/unitlap-blender/bin/python -B tools/blender/render.py replay.json lap --sequences
~/unitlap-broadcast/bin/python -B tools/blender/broadcast.py replay.json lap show --names "Drive A" "Drive B"
```

The last argument is a directory that must not exist yet, not even as a link. Nothing is ever overwritten.

| File | Content |
| --- | --- |
| `broadcast.mp4` | The film: H.264, 1920x1080, 50 frames per second, BT.709, no sound |
| `still_opening.png`, `still_lap.png`, `still_steering.png`, `still_results.png` | One picture of each part. Without a steering replay, `still_steering.png` is missing |

- **`--names FIRST SECOND`** has 1 to 16 characters for each driver: letters without accents, digits, spaces
  and `.` `+` `_` `-`, with at least one letter or digit. Others are refused. Long names are drawn smaller.
  The two words after `--names` are always names, also if they look like an option, such as `-h`.
  The default is `Drive 1` and `Drive 2`. The order is always that of the export, and the first drive is
  always cyan 01 and the second one orange 02, so equal names are fine too.
- **`--steering DRIVE MS`** shows the request that drive 1 or 2 made at that time, for example
  `--steering 1 5680`. See [below](#the-steering-replay) for which ones can be shown.
- **`--unverified-frames`** accepts frames without a `frames.json`. See [below](#the-frames-have-to-fit).

The example takes about 40 s on an M4 Max and becomes 36 s of film with 31 MB. The frames are read one pair at
a time, so a longer drive does not need more memory.

If something goes wrong, the reason goes to standard error and the exit status is not 0. Unusable inputs,
options and frames, also damaged ones, are found before the directory is made. If a later step fails, the
message says that the output is incomplete. The movie is called `incomplete.mp4` until ffmpeg has finished it
and all of it has been read back. Only then does it become `broadcast.mp4`. If somebody else has put a file
with that name there in the meantime, that file stays, the script fails and the movie is `incomplete.mp4`.
This takes a file system with hard links, like APFS. On others, like exFAT, the script stops before it draws
anything.

### What it shows

- **Opening:** the first frames, held for 3.5 s, with the course, both names and both steering delays.
- **The lap** at full speed, with each pair of frames once and in order. Its times are those of
  [the images](#what-the-images-show). The clock stops at the exact end of the longer drive. Speeds and events are
  the recorded ones, so an event between two frames keeps its own time.
- **Split:** the difference at the last gate that both drives have passed, and who was there first. It says
  nothing about who is ahead at the moment. The finish counts as a gate if both finished.
- **Acceleration**, only at changing speed: the difference between two neighboring recorded speeds, 1 ms
  apart, and not what the controller asked for.
- **The end of a drive** replaces its speed with its result and its exact time, which stay.
- **The map** has +y up. Drive 2 is a ring around the dot of drive 1, so you see both at the same place.
- **Results:** every gate with both times, or `NOT REACHED`. Only a finish counts as one, and the time of an
  exit or a timeout is never compared with it. The lowest clearance is the recorded one, below 1 cm in
  millimetres. A negative one is an overlap.

The bands leave every place free that a vehicle and its ring can reach in the images. The tests check that
against the camera of the renderer, so it holds only for its own frames.

These are two independent simulated drives. The film shows them side by side and says nothing about contact,
about what would happen on a shared road or about why one drive was faster.

### The steering replay

It shows one request from the moment it was made until it takes effect, in 20x slow motion with one frame for
each millisecond. For a delay of 150 ms the effect is first seen 150 frames, 3 s, after the request. It is a
diagram from the recorded values and not another Blender image. Curvature is in 1/m and positive to the left.
The distance is the sum of the straight lines between the samples.

A request can be shown if it is not 0, the drive has a steering delay, and it takes effect before the drive
ends. Without `--steering`, only requests of at least 0.001 1/m count:

1. the earliest one of both drives against a turn of at least 0.001 1/m that the vehicle is still making
2. if there is none, the earliest one of both drives.

At the same time drive 1 comes first. If there is no such request, the film has no steering replay. With
`--steering`, any request that can be shown is fine, however small. The time is a multiple of 10 ms.

The delay and the [limits](../../docs/export-format.md#limits-and-delay) are two things. If the limits take
something off the request, the replay says so and shows both values. Requests beyond 0.25 1/m are drawn at the
border of the plot, and the plan draws their line at 0.25 1/m and says so. The real value is beside them. The
replay does not say that a request caused the result.

### The frames have to fit

`frames.json` ties the frames to the exact bytes of the export. `broadcast.py` compares both, so it refuses
another export, also one with the drives swapped, and frames that are missing, additional, exchanged or
changed. This finds mistakes. It does not prove who made the files.

**Editing an image or rendering a scene again makes the sequence unusable here**, and there is no way to sign
it again. Keep the original frames for the broadcast and [change a copy](#change-a-scene-and-render-it-again).

Versions of `render.py` before the broadcast wrote no `frames.json`. If you have such frames and nobody
changed them, `--unverified-frames` accepts them with a warning, because nothing can show then that they
belong to the export. A `frames.json` that is there is always checked, also with this option.

### Fonts

On macOS the text is in Avenir Next and Menlo, which are part of the system. If one of them is missing,
everything is in the font that Pillow has built in. The film says the same with both, and the script prints
which one it used. There is no option for other fonts.

## Change a scene and render it again

The `.blend` files need no other file, no add-on and no script. Open them in Blender 4.5 and look in the
collections `Vehicle`, `Track`, `Camera` and `Lights`. The pod's parts and its ring belong to one empty,
`Cyan 01` or `Orange 02`, which carries the motion. The two softboxes belong to the camera and travel
with it, so the light is the same everywhere on the course.

Change a copy in a directory of its own. The frames in `lap` have to stay as they are for
[the broadcast](#make-a-broadcast), which refuses changed ones. `mkdir` fails if the directory is there already:

```sh
mkdir lap-edit && cp -n lap/drive_1.blend lap/drive_2.blend lap-edit/
```

Vehicle and camera have a keyframe at every frame, with straight lines between them. Markers on the
timeline name the checkpoints that the drive passed and its end, with the exact time. Each one is on the
first frame at or after its event.

A scene renders to `frames_1` or `frames_2` beside it, also after you have moved the directory. **This
replaces the images that are there:**

```sh
~/unitlap-blender/bin/python -c 'import bpy; bpy.ops.wm.open_mainfile(filepath="lap-edit/drive_1.blend"); bpy.ops.render.render(animation=True)'
```

For a video of the changed scenes, use the ffmpeg command [above](#make-a-video) in `lap-edit`. If you changed
only one of them, take the other sequence from `../lap/frames_2`.

Run `render.py` only as a process of its own, as above. It starts from an empty scene, so it refuses to
run inside a Blender that is open.

## What the images show

- **Time:** the video has 50 frames per second, and frame `f` shows the recorded sample at `20 * (f - 1)` ms.
  Nothing is interpolated. The last frame shows the exact end of the longer drive. That can be less than 20 ms
  after the frame before it, although every frame of the video lasts 20 ms. The example ends at 12,815 ms, 15 ms
  after the frame before. A drive that ends earlier is held at its last sample.
- **Two separate drives:** each image has only its own vehicle. The drives never share a road, so the images say
  nothing about contact.
- **Views:** both cameras look down from the south at a slight angle, with +x to the right. They have the same
  scale, 7.8 m across, and never turn. While the vehicles are up to 3.6 m apart, both cameras look at the point
  halfway between them and show the same piece of road. Farther apart, each one moves over to its own vehicle
  without a cut and keeps it within 2.5 m of the middle of the image.
- **The ring** has its outer border where the disk of the model has it, 0.9 m from the center. The arrowhead in
  it points along the heading. The pod is decoration and lies within the ring.
- **Clearance:** an exit is an overlap of a few millimetres or centimetres, and a pixel is 8 mm wide. Take
  clearances and results from the document and not from the images.
- **Gates** are timed at the center of the disk and not at the nose. The line is the middle of the checkered
  band, and on a circuit it is the start too. The vehicle can be up to 2 cm past it at the recorded time.
- **Decoration:** curbs, apron, gravel, rails and lamps are not part of the simulation.

The document is checked before anything is drawn. Only version 1 is accepted, with the documented 4 m road
and 0.9 m disk. Unknown fields are ignored.

## Checks

The tests need Python 3.11 or newer and nothing else, also not Blender:

```sh
python3 -B -m unittest discover -s tools/blender -p "test_*.py"
```

This one takes the environment from above. It renders made-up drives to a temporary directory, opens the
saved scenes and compares the vehicle, the camera and the markers at every frame. It also does this for the
exports that you name. It compares `frames.json` with the frames too:

```sh
~/unitlap-blender/bin/python -B tools/blender/check_blender.py replay.json
```

This one takes the environment of the broadcast and needs ffprobe beside ffmpeg. It makes films from small made-up
frames, reads them back and compares every frame, tries what has to fail, and looks for text that overlaps
with both sets of fonts. It takes about 25 s and also draws pictures of the exports that you name:

```sh
~/unitlap-broadcast/bin/python -B tools/blender/check_broadcast.py replay.json
```

CI runs none of them. No check judges how the images look, so look at them yourself after a change to `scene.py`,
`pod.py` or `artwork.py`.
