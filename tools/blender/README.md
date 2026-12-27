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

## Change a scene and render it again

The `.blend` files need no other file, no add-on and no script. Open them in Blender 4.5 and look in the
collections `Vehicle`, `Track`, `Camera` and `Lights`. The pod's parts and its ring belong to one empty,
`Cyan 01` or `Orange 02`, which carries the motion. The two softboxes belong to the camera and travel
with it, so the light is the same everywhere on the course.

Vehicle and camera have a keyframe at every frame, with straight lines between them. Markers on the
timeline name the checkpoints that the drive passed and its end, with the exact time. Each one is on the
first frame at or after its event.

A scene renders to `frames_1` or `frames_2` beside it, also after you have moved the directory. **This
replaces the images that are there:**

```sh
~/unitlap-blender/bin/python -c 'import bpy; bpy.ops.wm.open_mainfile(filepath="lap/drive_1.blend"); bpy.ops.render.render(animation=True)'
```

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
exports that you name:

```sh
~/unitlap-blender/bin/python -B tools/blender/check_blender.py replay.json
```

CI runs neither. No check judges how the images look, so look at them yourself after a change to `scene.py`
or `pod.py`.
