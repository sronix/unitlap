"""Builds the Blender scene of one drive: the road, the pod, the lights and the camera.

Everything is made here from meshes and procedural materials. A saved scene needs no other
file and no script, and its motion is ordinary keyframes.
"""

import math

import bpy
import mathutils
import numpy

import framing
import pod
import replay as replays
from road import Mesh, Path, strip_faces

CYAN, ORANGE = (0.001, 0.55, 0.877), (0.978, 0.135, 0.003)
IVORY = (0.80, 0.74, 0.60)
PODS = [("Cyan 01", CYAN), ("Orange 02", ORANGE)]

# Offsets from the center of the road in metres, going outwards on both sides.
EDGE = replays.ROAD_WIDTH / 2
CURB = EDGE + 0.30
APRON = CURB + 0.85
RAIL = 3.72
GRAVEL = 4.35
CURB_BLOCK = 0.5
POST_SPACING = 2.0
# How far the ground goes on past the road. A camera sees up to 9 m of it.
GROUND_MARGIN = 14.0

# Heights in metres. The painted lines are far enough apart not to flicker.
GROUND_Z, APRON_Z, LINE_Z, GATE_Z = -0.030, -0.006, 0.002, 0.004
# The tops of the posts. The reflectors and the lamps stand on them.
RAIL_TOP, LAMP_POST_TOP = 0.310, 0.195


def build(replay, index):
    """Replaces the current scene by the one of a drive, numbered from 0."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = f"Drive {index + 1}"
    _forget_home()
    run = replay.runs[index]
    frames = range(1, replay.last_frame + 1)
    _settings(scene, index, replay.last_frame)

    materials = _Materials()
    path = Path(replay.road)
    _track(_collection(scene, "Track"), materials, path, replay.road)
    vehicle = _vehicle(_collection(scene, "Vehicle"), materials, index, replay.disk_radius)
    poses = [run.pose(frame) for frame in frames]
    _animate(vehicle, "location", [(pose.x, pose.y, 0.0) for pose in poses])
    _animate(vehicle, "rotation_euler", [(0.0, 0.0, pose.heading) for pose in poses])

    camera = _camera(scene, _collection(scene, "Camera"))
    looking_at = [framing.targets(replay, frame)[index] for frame in frames]
    _animate(camera, "location", [camera_location(target) for target in looking_at])
    _lights(scene, _collection(scene, "Lights"), camera)

    for event in run.events:
        scene.timeline_markers.new(event.label, frame=event.frame)


def _forget_home():
    """Clears the home directory that the file browsers of the default windows start in."""
    for screen in bpy.data.screens:
        for area in screen.areas:
            for space in area.spaces:
                if space.type == "FILE_BROWSER" and space.params:
                    # The first text only overwrites the bytes that a short one leaves behind.
                    for directory in (b"/" + b"x" * 1000, b"//"):
                        space.params.directory = directory


def camera_location(target, distance=40.0):
    """A place from which the camera looks at a point on the ground."""
    x, y = target
    return x, y - distance * math.sin(framing.TILT), distance * math.cos(framing.TILT)


def _collection(scene, name):
    collection = bpy.data.collections.new(name)
    scene.collection.children.link(collection)
    return collection


def _settings(scene, index, last_frame):
    scene.frame_start, scene.frame_end = 1, last_frame
    render = scene.render
    render.engine = "BLENDER_EEVEE_NEXT"
    render.resolution_x, render.resolution_y = framing.PANEL
    render.resolution_percentage = 100
    render.pixel_aspect_x = render.pixel_aspect_y = 1.0
    render.fps, render.fps_base = replays.FPS, 1.0
    render.use_motion_blur = False
    render.use_compositing = render.use_sequencer = False
    render.film_transparent = False
    render.dither_intensity = 1.0
    render.image_settings.file_format = "PNG"
    render.image_settings.color_mode = "RGB"
    render.image_settings.color_depth = "8"
    render.image_settings.compression = 15
    # Blender would write the date, the path of the scene and more into every image.
    for name in dir(render):
        if name.startswith("use_stamp"):
            setattr(render, name, False)
    render.filepath = frames_path(index)
    render.use_file_extension = True
    eevee = scene.eevee
    eevee.taa_render_samples = 12
    eevee.use_raytracing = False
    eevee.shadow_ray_count = 2
    eevee.shadow_step_count = 6
    scene.display_settings.display_device = "sRGB"
    view = scene.view_settings
    view.view_transform = "AgX"
    view.look = "AgX - Very High Contrast"
    view.exposure, view.gamma = -0.78, 1.0


def frames_path(index):
    """Where a scene renders its frames to, relative to the .blend file."""
    return f"//frames_{index + 1}/####.png"


def _animate(item, name, values):
    """One keyframe per frame from frame 1 on, with straight lines between them."""
    for frame, value in enumerate(values, 1):
        setattr(item, name, value)
        item.keyframe_insert(name, frame=frame)
    for curve in item.animation_data.action.fcurves:
        for key in curve.keyframe_points:
            key.interpolation = "LINEAR"


def _add(collection, name, mesh, material, parent=None, smooth=False, attributes=None):
    data = bpy.data.meshes.new(name)
    data.from_pydata(mesh.points, [], mesh.faces)
    for key, values in (attributes or {}).items():
        data.attributes.new(key, "FLOAT", "POINT").data.foreach_set("value", values)
    data.materials.append(material)
    if smooth:
        data.shade_smooth()
    data.validate()
    item = bpy.data.objects.new(name, data)
    item.parent = parent
    collection.objects.link(item)
    return item


def _box(center, size, turn=0.0):
    """An upright box on `center` = (x, y, z of its underside)."""
    x, y, z = center
    a, b = size[0] / 2, size[1] / 2
    cos, sin = math.cos(turn), math.sin(turn)
    outline = [
        (x + u * cos - v * sin, y + u * sin + v * cos)
        for u, v in ((-a, -b), (a, -b), (a, b), (-a, b))
    ]
    return pod.plate(outline, z, z + size[2])


# The track


def _track(collection, materials, path, road):
    _ground(collection, materials, path)
    across = [EDGE + 0.02 - (2 * EDGE + 0.04) * i / 24 for i in range(25)]
    asphalt = path.sweep([(offset, 0.0) for offset in across])
    offsets = across * (len(asphalt.points) // len(across))
    _add(collection, "Asphalt", asphalt, materials.asphalt(), attributes={"offset": offsets})
    lines, aprons, rails = [], [], []
    red, ivory = [], []
    blocks = path.split(CURB_BLOCK)
    for side in (1, -1):
        lines.append(_ribbon(path, side, [(EDGE - 0.055, LINE_Z), (EDGE, LINE_Z)]))
        aprons.append(
            _ribbon(
                path,
                side,
                [
                    (EDGE, -0.02),
                    (CURB - 0.02, APRON_Z),
                    (APRON - 0.015, APRON_Z),
                    (APRON, APRON_Z - 0.006),
                    (APRON, GROUND_Z - 0.02),
                ],
            )
        )
        for low, high in ((0.13, 0.19), (0.25, RAIL_TOP)):
            rails.append(_ribbon(path, side, _rail_section(low, high)))
        for i, (start, end) in enumerate(zip(blocks, blocks[1:])):
            (red if i % 2 else ivory).append(_curb_block(path, side, start, end))
    _add(collection, "Edge lines", pod.joined(lines), materials.paint("Line paint", IVORY))
    _add(
        collection, "Curbs red", pod.joined(red), materials.paint("Curb red", (0.52, 0.022, 0.014))
    )
    _add(collection, "Curbs ivory", pod.joined(ivory), materials.paint("Curb ivory", IVORY))
    _add(collection, "Apron", pod.joined(aprons), materials.apron())
    steel = materials.steel()
    _add(collection, "Rails", pod.joined(rails), steel, smooth=True)
    posts, reflectors = [], []
    for distance in path.split(POST_SPACING)[: -1 if path.closed else None]:
        turn = path.heading(distance)
        for side in (1, -1):
            posts.append(
                _box(
                    (*path.at(distance, side * (RAIL + 0.07)), GROUND_Z - 0.02),
                    (0.07, 0.05, RAIL_TOP - GROUND_Z + 0.02),
                    turn,
                )
            )
            reflectors.append(
                _box(
                    (*path.at(distance, side * (RAIL + 0.05)), RAIL_TOP), (0.09, 0.045, 0.022), turn
                )
            )
    _add(collection, "Rail posts", pod.joined(posts), steel)
    _add(
        collection,
        "Reflectors",
        pod.joined(reflectors),
        materials.glow("Reflector", (0.9, 0.05, 0.015), 0.8),
    )
    _gates(collection, materials, path, road)


def _ribbon(path, side, section):
    """A strip on one side, from a section that goes outwards."""
    return path.sweep(
        [(side * offset, z) for offset, z in (section[::-1] if side > 0 else section)]
    )


def _rail_section(low, high):
    """The rounded front and the flat back of a steel beam."""
    middle, half = (low + high) / 2, (high - low) / 2
    front = [
        (
            RAIL + 0.022 - 0.022 * math.sin(math.pi * i / 8),
            middle - half * math.cos(math.pi * i / 8),
        )
        for i in range(9)
    ]
    return [*front, (RAIL + 0.05, high), (RAIL + 0.05, low), front[0]]


def _curb_block(path, side, start, end):
    """One stone of a curb: flat at the road, higher outside and bevelled all around."""
    gap, bevel = 0.005, 0.026
    section = [
        (EDGE, 0.0),
        (EDGE + 0.025, 0.010),
        (CURB - 0.06, 0.042),
        (CURB - 0.03, 0.042),
        (CURB, 0.020),
        (CURB, GROUND_Z),
    ]
    ends = [(start + gap, 0.0), (start + bevel, 1.0), (end - bevel, 1.0), (end - gap, 0.0)]
    inner = [start + bevel + (end - start - 2 * bevel) * i / 5 for i in range(1, 5)]
    rows = [ends[0], ends[1], *((distance, 1.0) for distance in inner), ends[2], ends[3]]
    points = []
    for distance, full in rows:
        for offset, z in section:
            z = z if full or z <= 0.0 else max(z - 0.018, 0.0)
            points.append((*path.at(distance, side * offset), z))
    faces = strip_faces(len(rows), len(section))
    n, last = len(section), (len(rows) - 1) * len(section)
    faces += [tuple(range(n)), tuple(range(last + n - 1, last - 1, -1))]
    return Mesh(points, [face[::-1] for face in faces] if side > 0 else faces)


def _ground(collection, materials, path):
    """One surface for the gravel and the grass, which knows how far the road is."""
    count = math.ceil(path.end - path.start) + 1
    line = numpy.array(
        [path.at(path.start + (path.end - path.start) * i / (count - 1)) for i in range(count)]
    )
    low, high = line.min(axis=0) - GROUND_MARGIN, line.max(axis=0) + GROUND_MARGIN
    columns, rows = (int(n) + 1 for n in numpy.ceil((high - low) / 0.5))
    xs, ys = numpy.linspace(low[0], high[0], columns), numpy.linspace(high[1], low[1], rows)
    grid = numpy.stack(numpy.meshgrid(xs, ys), axis=-1).reshape(-1, 2)
    nearest = numpy.full(len(grid), numpy.inf)
    for a, b in zip(line, line[1:]):
        along = b - a
        t = numpy.clip((grid - a) @ along / (along @ along), 0.0, 1.0)
        nearest = numpy.minimum(nearest, numpy.linalg.norm(grid - a - t[:, None] * along, axis=1))
    points = [(x, y, GROUND_Z) for x, y in grid.tolist()]
    faces = [face[::-1] for face in strip_faces(rows, columns)]
    _add(
        collection,
        "Ground",
        Mesh(points, faces),
        materials.ground(),
        attributes={"distance": nearest.tolist()},
    )


def _gates(collection, materials, path, road):
    white, black = (
        materials.paint("Gate white", (0.86, 0.84, 0.78)),
        materials.paint("Gate black", (0.006, 0.006, 0.007)),
    )
    lights, bases = [], []
    for gate in road.gates:
        if gate.kind == "start" and road.closed:
            continue  # The finish is the same line.
        name = gate.kind.capitalize() + (f" {gate.number}" if gate.number else "")
        if gate.kind == "finish":
            size = replays.ROAD_WIDTH / 20
            for shade, material in enumerate((white, black)):
                squares = [
                    _across(
                        gate, column * size, (column + 1) * size, (row - 2) * size, (row - 1) * size
                    )
                    for row in range(4)
                    for column in range(20)
                    if (row + column) % 2 == shade
                ]
                _add(
                    collection, f"{name} {('white', 'black')[shade]}", pod.joined(squares), material
                )
        else:
            half = 0.06 if gate.kind == "start" else 0.035
            _add(collection, name, _across(gate, 0.0, replays.ROAD_WIDTH, -half, half), white)
        turn = math.atan2(gate.left[1] - gate.right[1], gate.left[0] - gate.right[0])
        for outside in (-0.62, replays.ROAD_WIDTH + 0.62):
            x, y = _on_gate(gate, outside, 0.0)
            bases.append(_box((x, y, APRON_Z - 0.01), (0.15, 0.15, 0.03), turn))
            bases.append(_box((x, y, APRON_Z), (0.075, 0.075, LAMP_POST_TOP - APRON_Z), turn))
            lights.append(_box((x, y, LAMP_POST_TOP), (0.095, 0.095, 0.045), turn))
    _add(
        collection,
        "Timing lamp posts",
        pod.joined(bases),
        materials.paint("Lamp post", (0.012, 0.013, 0.015)),
    )
    _add(
        collection,
        "Timing lamps",
        pod.joined(lights),
        materials.glow("Amber lamp", (1.0, 0.22, 0.002), 1.5),
    )


def _on_gate(gate, across, along):
    """A point `across` metres from the right end and `along` metres past the line."""
    (lx, ly), (rx, ry) = gate.left, gate.right
    ux, uy = (lx - rx) / replays.ROAD_WIDTH, (ly - ry) / replays.ROAD_WIDTH
    return rx + across * ux + along * uy, ry + across * uy - along * ux


def _across(gate, right, left, back, front):
    corners = [(right, back), (right, front), (left, front), (left, back)]
    return Mesh([(*_on_gate(gate, *corner), GATE_Z) for corner in corners], [(0, 1, 2, 3)])


# The vehicle


def _vehicle(collection, materials, index, radius):
    name, color = PODS[index]
    vehicle = bpy.data.objects.new(name, None)
    vehicle.empty_display_type = "ARROWS"
    collection.objects.link(vehicle)
    glossy, carbon = materials.glass(), materials.carbon()
    parts = [
        ("Body", pod.body_shell(), materials.body(name, color), True),
        ("Canopy", pod.canopy_shell(), glossy, True),
        ("Undertray", pod.undertray(), carbon, False),
        ("Aerofoil", pod.wing(), carbon, False),
        ("Aerofoil mounts", pod.wing_mounts(), carbon, False),
        ("Fin", pod.fin(), carbon, False),
        ("Vents", pod.vents(), carbon, True),
        ("Seams", pod.seams(), carbon, True),
        ("Marks", pod.marks(index + 1), materials.paint("Marks", (0.88, 0.85, 0.76), 0.3), True),
        ("Lamp housings", pod.lamp_housings(), glossy, True),
        ("Front lights", pod.lamps(), materials.glow("Front light", (0.85, 0.93, 1.0), 6.0), True),
        (
            "Tail lights",
            pod.tail_lamps(),
            materials.glow("Tail light", (1.0, 0.02, 0.01), 3.0),
            True,
        ),
    ]
    guide = materials.glow(f"{name} ring", color, 1.7)
    parts += [
        ("Ring", pod.ring(radius), guide, False),
        ("Chevron", pod.chevron(radius), guide, False),
    ]
    for part, mesh, material, smooth in parts:
        item = _add(collection, f"{name} {part.lower()}", mesh, material, vehicle, smooth)
        if part in ("Ring", "Chevron"):
            item.visible_shadow = False
    return vehicle


# The camera and the lights


def _camera(scene, collection):
    data = bpy.data.cameras.new("Camera")
    data.type = "ORTHO"
    data.ortho_scale = framing.SCALE
    data.sensor_fit = "AUTO"
    data.clip_start, data.clip_end = 1.0, 100.0
    camera = bpy.data.objects.new("Camera", data)
    camera.rotation_euler = (framing.TILT, 0.0, 0.0)
    collection.objects.link(camera)
    scene.camera = camera
    return camera


def _lights(scene, collection, camera):
    """A sun for the whole course and two softboxes that travel with the camera.

    Standing still, the softboxes would light one end of a course more than the other and
    glare on the road below them. Like this the light is the same in both images.
    """

    def light(name, kind, place, energy, color):
        data = bpy.data.lights.new(name, kind)
        data.energy, data.color = energy, color
        item = bpy.data.objects.new(name, data)
        collection.objects.link(item)
        # From its place it shines at the point that the camera looks at.
        toward = mathutils.Vector(place)
        return item, data, toward.to_track_quat("Z", "Y").to_matrix().to_4x4(), toward

    sun, data, turn, toward = light("Warm sun", "SUN", (-23, 26, 26), 5.7, (1.0, 0.86, 0.68))
    data.angle = 0.078
    sun.matrix_world = mathutils.Matrix.Translation(toward) @ turn

    view = (
        mathutils.Matrix.Translation(camera_location((0.0, 0.0)))
        @ camera.rotation_euler.to_matrix().to_4x4()
    )
    for name, place, energy, color, size in (
        ("Cool softbox", (26, 3, 27), 6900, (0.62, 0.80, 1.0), 26),
        ("Neutral softbox", (-2, 27, 31), 13300, (1.0, 0.97, 0.93), 18),
    ):
        box, data, turn, toward = light(name, "AREA", place, energy, color)
        data.size = size
        # Enough for a clear reflection that does not wash out the paint and the marks.
        data.specular_factor = 0.45
        box.parent = camera
        box.matrix_local = view.inverted() @ mathutils.Matrix.Translation(toward) @ turn

    world = bpy.data.worlds.new("Sky")
    scene.world = world
    world.use_nodes = True
    background = world.node_tree.nodes["Background"]
    background.inputs["Color"].default_value = (0.24, 0.40, 0.68, 1.0)
    background.inputs["Strength"].default_value = 0.45


# Materials


class _Materials:
    """Makes the materials. All textures are calculated from positions, without images."""

    def _new(self, name, color=None, roughness=0.5, **inputs):
        material = bpy.data.materials.new(name)
        material.use_nodes = True
        surface = material.node_tree.nodes["Principled BSDF"]
        if color:
            surface.inputs["Base Color"].default_value = (*color, 1.0)
            material.diffuse_color = (*color, 1.0)
        surface.inputs["Roughness"].default_value = roughness
        for key, value in inputs.items():
            surface.inputs[key.replace("_", " ")].default_value = value
        return material, _Nodes(material.node_tree, surface)

    def body(self, name, color):
        return self._new(
            f"{name} paint", color, 0.24, Metallic=0.36, Coat_Weight=1.0, Coat_Roughness=0.04
        )[0]

    def glass(self):
        return self._new(
            "Smoked glass", (0.004, 0.005, 0.007), 0.06, Coat_Weight=1.0, Coat_Roughness=0.02
        )[0]

    def glow(self, name, color, strength):
        # Dark by itself, so that sunlight does not wash out its color.
        material, nodes = self._new(name, tuple(0.15 * c for c in color), 0.4)
        nodes.surface.inputs["Emission Color"].default_value = (*color, 1.0)
        nodes.surface.inputs["Emission Strength"].default_value = strength
        return material

    def carbon(self):
        material, nodes = self._new("Carbon", None, 0.33, Coat_Weight=0.6, Coat_Roughness=0.1)
        weave = nodes.add("ShaderNodeTexChecker", Scale=45.0)
        nodes.link(nodes.add("ShaderNodeTexCoord").outputs["Object"], weave.inputs["Vector"])
        weave.inputs["Color1"].default_value = (0.010, 0.011, 0.013, 1.0)
        weave.inputs["Color2"].default_value = (0.026, 0.028, 0.032, 1.0)
        nodes.link(weave.outputs["Color"], nodes.surface.inputs["Base Color"])
        return material

    def paint(self, name, color, roughness=0.5):
        """Paint on the road or on stone, a little uneven."""
        material, nodes = self._new(name, color, roughness)
        worn = nodes.ramp(
            nodes.noise(9.0, detail=4.0), [(0.30, (*(0.72 * c for c in color),)), (0.55, color)]
        )
        nodes.link(worn, nodes.surface.inputs["Base Color"])
        return material

    def steel(self):
        return self._new("Steel", (0.56, 0.57, 0.58), 0.38, Metallic=0.55)[0]

    def apron(self):
        material, nodes = self._new("Apron teal", None, 0.55)
        color = nodes.ramp(
            nodes.noise(3.0, detail=6.0),
            [(0.30, (0.004, 0.085, 0.092)), (0.70, (0.008, 0.135, 0.140))],
        )
        nodes.link(color, nodes.surface.inputs["Base Color"])
        nodes.bump(nodes.noise(45.0), 0.10, 0.004)
        return material

    def asphalt(self):
        material, nodes = self._new("Asphalt", None, 0.72)
        grain = nodes.noise(34.0, detail=5.0, roughness=0.75)
        base = nodes.ramp(
            grain,
            [
                (0.34, (0.020, 0.021, 0.024)),
                (0.52, (0.040, 0.041, 0.045)),
                (0.68, (0.080, 0.080, 0.084)),
            ],
        )
        patches = nodes.ramp(
            nodes.noise(0.55, detail=4.0), [(0.35, (0.72, 0.72, 0.74)), (0.65, (1.12, 1.10, 1.08))]
        )
        color = nodes.multiply(base, patches)
        # Rubber on both sides of the middle, where the wheels go.
        offset = nodes.add("ShaderNodeAttribute")
        offset.attribute_name = "offset"
        wobble = nodes.math(
            "ADD", offset.outputs["Fac"], nodes.math("MULTIPLY", nodes.noise(0.5), 0.5)
        )
        track = nodes.ramp(
            nodes.math("ABSOLUTE", nodes.math("SUBTRACT", wobble, 0.25)),
            [
                (0.05, (0.90,) * 3),
                (0.38, (0.66,) * 3),
                (0.62, (0.74,) * 3),
                (1.0, (1.0,) * 3),
            ],
        )
        nodes.link(nodes.multiply(color, track), nodes.surface.inputs["Base Color"])
        nodes.bump(grain, 0.22, 0.006)
        return material

    def ground(self):
        material, nodes = self._new("Gravel and grass", None, 0.9)
        cells = nodes.add("ShaderNodeTexVoronoi", Scale=27.0)
        nodes.link(nodes.position(), cells.inputs["Vector"])
        tint = nodes.add("ShaderNodeSeparateColor")
        nodes.link(cells.outputs["Color"], tint.inputs["Color"])
        stones = nodes.ramp(
            tint.outputs["Red"],
            [(0.0, (0.17, 0.14, 0.105)), (0.5, (0.25, 0.21, 0.16)), (1.0, (0.36, 0.315, 0.25))],
        )
        gaps = nodes.ramp(cells.outputs["Distance"], [(0.25, (1.0,) * 3), (0.75, (0.45,) * 3)])
        gravel = nodes.multiply(stones, gaps)
        grass = nodes.ramp(
            nodes.noise(26.0, detail=5.0),
            [
                (0.30, (0.006, 0.020, 0.010)),
                (0.50, (0.016, 0.050, 0.020)),
                (0.72, (0.045, 0.095, 0.034)),
            ],
        )
        shade = nodes.ramp(nodes.noise(0.7, detail=3.0), [(0.3, (0.7,) * 3), (0.7, (1.15,) * 3)])
        distance = nodes.add("ShaderNodeAttribute")
        distance.attribute_name = "distance"
        uneven = nodes.math(
            "ADD",
            distance.outputs["Fac"],
            nodes.math("MULTIPLY", nodes.math("SUBTRACT", nodes.noise(5.0, detail=5.0), 0.5), 0.7),
        )
        blend = nodes.add("ShaderNodeMapRange")
        nodes.link(uneven, blend.inputs["Value"])
        blend.inputs["From Min"].default_value, blend.inputs["From Max"].default_value = (
            GRAVEL - 0.03,
            GRAVEL + 0.03,
        )
        color = nodes.mix(blend.outputs["Result"], gravel, nodes.multiply(grass, shade))
        nodes.link(color, nodes.surface.inputs["Base Color"])
        nodes.bump(nodes.math("MULTIPLY", cells.outputs["Distance"], -1.0), 0.5, 0.02)
        return material


class _Nodes:
    """Short forms for the shader nodes that the materials share."""

    def __init__(self, tree, surface):
        self.tree = tree
        self.surface = surface

    def add(self, kind, **inputs):
        node = self.tree.nodes.new(kind)
        for key, value in inputs.items():
            node.inputs[key].default_value = value
        return node

    def link(self, output, target):
        self.tree.links.new(output, target)

    def position(self):
        """The place in the world, turned: level cuts through a noise show its grid."""
        turned = self.add("ShaderNodeMapping", Rotation=(0.61, 0.43, 0.27))
        self.link(self.add("ShaderNodeNewGeometry").outputs["Position"], turned.inputs["Vector"])
        return turned.outputs["Vector"]

    def noise(self, scale, detail=3.0, roughness=0.5):
        node = self.add("ShaderNodeTexNoise", Scale=scale, Detail=detail, Roughness=roughness)
        self.link(self.position(), node.inputs["Vector"])
        return node.outputs["Fac"]

    def ramp(self, value, stops):
        node = self.add("ShaderNodeValToRGB")
        elements = node.color_ramp.elements
        while len(elements) < len(stops):
            elements.new(0.5)
        for element, (position, color) in zip(elements, stops):
            element.position, element.color = position, (*color, 1.0)
        self.link(value, node.inputs["Fac"])
        return node.outputs["Color"]

    def mix(self, factor, a, b, blend="MIX"):
        node = self.add("ShaderNodeMix")
        node.data_type, node.blend_type = "RGBA", blend
        if isinstance(factor, float):
            node.inputs[0].default_value = factor
        else:
            self.link(factor, node.inputs[0])
        self.link(a, node.inputs[6])
        self.link(b, node.inputs[7])
        return node.outputs[2]

    def multiply(self, a, b):
        return self.mix(1.0, a, b, "MULTIPLY")

    def math(self, operation, a, b=None):
        node = self.add("ShaderNodeMath")
        node.operation = operation
        for value, target in zip((a, b), node.inputs):
            if isinstance(value, float):
                target.default_value = value
            elif value is not None:
                self.link(value, target)
        return node.outputs["Value"]

    def bump(self, height, strength, distance):
        node = self.add("ShaderNodeBump", Strength=strength, Distance=distance)
        self.link(height, node.inputs["Height"])
        self.link(node.outputs["Normal"], self.surface.inputs["Normal"])
