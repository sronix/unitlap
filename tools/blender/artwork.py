"""The pictures of the broadcast: the lap, the steering example and the results.

Every value comes from `telemetry.py`, and `layout.py` has the places on the cameras'
images. This is the only part besides `canvas.py` that needs Pillow.
"""

import math

from PIL import Image

import layout
import telemetry
from canvas import DRIVERS, INK, IVORY, LIME, RULE, SLATE, Canvas

SURFACE = "#161c23"
ROAD = "#232c35"

OUTCOMES = {"finish": "FINISHED", "exit": "LEFT THE ROAD", "timeout": "TIME LIMIT"}


class Artwork:
    """Draws one show. Every method returns a whole new image."""

    def __init__(self, recording, names, fonts):
        self.recording = recording
        self.names = names
        self.fonts = fonts
        self._map = layout.course_map(recording.replay)
        self._bands, self._mask = self._lap_background()
        self._strip = self._intro_strip()

    # The lap

    def lap(self, panels, time_ms, intro=0.0):
        """Both cameras' images with the state at a time.

        `intro` is how much of the strip that introduces the drives is there, from 0 to 1.
        """
        image = Image.new("RGB", (layout.WIDTH, layout.HEIGHT))
        for index, panel in enumerate(panels):
            image.paste(panel, (index * layout.WIDTH // 2, 0))
        height = round(intro * self._strip.height)
        if height:
            image.paste(
                self._strip.crop(
                    (0, self._strip.height - height, layout.WIDTH, self._strip.height)
                ),
                (0, layout.TOP),
            )
        image.paste(self._bands, (0, 0), self._mask)
        canvas = Canvas(image, self.fonts)
        canvas.number((960, 65), telemetry.seconds(time_ms, 2), 46, align="middle")
        if intro:
            canvas.text((1888, 32), "SIDE BY SIDE", 18, SLATE, kind="medium", align="right")
            canvas.text(
                (1888, 66), "TWO INDEPENDENT SIMULATED DRIVES", 26, width=600, align="right"
            )
        else:
            self._split(canvas, self.recording.latest_split(time_ms))
        for drive in self.recording.drives:
            self._driver(canvas, drive, time_ms)
        # Drive 2 first: its ring goes around the dot of drive 1.
        for drive in reversed(self.recording.drives):
            index = min(time_ms, drive.run.elapsed_ms)
            place = self._map((drive.run.x[index], drive.run.y[index]))
            color = DRIVERS[drive.number - 1]
            if drive.number == 1:
                canvas.dot(place, layout.DOT + 2, INK)
                canvas.dot(place, layout.DOT, color)
            else:
                canvas.ring(place, layout.RING + 1, layout.RING_WIDTH + 2, INK)
                canvas.ring(place, layout.RING, layout.RING_WIDTH, color)
        return image

    def _lap_background(self):
        """What never changes during the lap, and a mask of where it is."""
        image = Image.new("RGB", (layout.WIDTH, layout.HEIGHT), INK)
        mask = Image.new("RGB", image.size)
        cover = Canvas(mask, self.fonts)
        cover.box(0, 0, layout.WIDTH, layout.TOP, IVORY)
        cover.box(0, layout.BOTTOM, layout.WIDTH, layout.HEIGHT, IVORY)
        cover.box(*self._divider(), IVORY)
        cover.polygon(layout.MAP_TAB, IVORY)
        # The shapes are one color, so any channel tells how much of a pixel they cover.
        mask = mask.getchannel(0).point(lambda value: min(255, value * 255 // 0xF7))

        canvas = Canvas(image, self.fonts)
        canvas.box(*self._divider(), RULE)
        canvas.polygon(layout.MAP_TAB, INK)
        canvas.box(0, 0, layout.WIDTH, layout.TOP, INK)
        canvas.box(0, layout.BOTTOM, layout.WIDTH, layout.HEIGHT, INK)
        self._masthead(canvas)
        canvas.text((960, 23), "RACE CLOCK", 16, SLATE, kind="medium", align="middle")
        canvas.polygon([(902, 74), (1022, 74), (1018, 79), (898, 79)], LIME)
        for drive, left in zip(self.recording.drives, layout.DRIVERS_X):
            top, bottom = layout.BOTTOM, layout.HEIGHT
            canvas.polygon(
                [(left, top), (left + 96, top), (left + 74, bottom), (left, bottom)],
                DRIVERS[drive.number - 1],
            )
            canvas.number((left + 42, 1027), f"{drive.number:02}", 46, INK, "middle")
            canvas.text((left + 116, 982), self.names[drive.number - 1], 34, width=370)
            canvas.box(left + 116, 996, left + 784, 998, RULE)
            canvas.text((left + 608, 1021), "STEERING DELAY", 18, SLATE, 176, "medium")
            self._quantity(canvas, (left + 608, 1060), f"{drive.run.delay_ms:3}", "ms")
        self._course(canvas)
        return image, mask

    def _divider(self):
        middle, half = layout.WIDTH // 2, layout.DIVIDER // 2
        return middle - half, 0, middle + half, layout.HEIGHT

    def _masthead(self, canvas, title=None, below=None):
        """The left part of the upper band, which every picture has."""
        for x, color in ((32, IVORY), (50, LIME)):
            canvas.polygon([(x + 12, 28), (x + 24, 28), (x + 12, 60), (x, 60)], color)
        canvas.text((88, 57), "UnitLap", 36)
        canvas.box(244, 24, 246, 66, RULE)
        road = self.recording.replay.road
        count = sum(gate.kind == "checkpoint" for gate in road.gates)
        course = f"CLOSED COURSE, {count} CHECKPOINTS" if road.closed else "OPEN COURSE"
        canvas.text((268, 46), title or self.recording.track.upper(), 28, width=460)
        canvas.text((268, 72), below or course, 18, SLATE, 460, "medium")

    def _chip(self, canvas, number, left, baseline, size=24):
        """The number of a drive on its color."""
        top, bottom, width = baseline - size * 1.05, baseline + size * 0.3, size * 1.9
        slant = size * 0.3
        canvas.polygon(
            [
                (left + slant, top),
                (left + width, top),
                (left + width - slant, bottom),
                (left, bottom),
            ],
            DRIVERS[number - 1],
        )
        middle = left + width / 2
        canvas.number((middle, baseline), f"{number:02}", size, INK, "middle")
        return width

    def _course(self, canvas):
        road = self.recording.replay.road
        # The points of the road are less than a pixel apart here, which would make it rough.
        points = [self._map(point) for point in (*road.center[::15], road.center[-1])]
        canvas.line(points, 5, SLATE)
        for gate in road.gates:
            if gate.kind == "start" and road.closed:
                continue
            (ax, ay), (bx, by) = self._map(gate.left), self._map(gate.right)
            stretch = 8 / math.dist((ax, ay), (bx, by))
            dx, dy = (bx - ax) * stretch, (by - ay) * stretch
            x, y = (ax + bx) / 2, (ay + by) / 2
            color = LIME if gate.kind == "finish" else IVORY
            canvas.line([(x - dx, y - dy), (x + dx, y + dy)], 3, color)

    def _intro_strip(self):
        image = Image.new("RGB", (layout.WIDTH, layout.INTRO - layout.TOP), INK)
        canvas = Canvas(image, self.fonts)
        canvas.box(0, 0, layout.WIDTH, 2, RULE)
        for drive, left in zip(self.recording.drives, (32, 992)):
            shift = self._chip(canvas, drive.number, left, 41, 30)
            canvas.text((left + shift + 18, 41), self.names[drive.number - 1], 34, width=390)
            canvas.text((left + 680, 40), "STEERING DELAY", 20, SLATE, 190, "medium", "right")
            self._quantity(canvas, (left + 700, 41), f"{drive.run.delay_ms:3}", "ms")
        return image

    def _split(self, canvas, split):
        if split is None:
            canvas.text((1888, 32), "LATEST SPLIT", 18, SLATE, kind="medium", align="right")
            canvas.text((1888, 66), "NONE IN COMMON", 26, SLATE, align="right")
            return
        label = f"SPLIT AT {split.gate.upper()}"
        canvas.text((1888, 32), label, 18, SLATE, 420, "medium", "right")
        if split.first is None:
            canvas.text((1700, 66), "TIE", 28, align="right")
        else:
            self._chip(canvas, split.first, 1500, 66, 26)
            canvas.text((1700, 66), "FIRST BY", 28, width=130, align="right")
        canvas.number((1866, 66), telemetry.seconds(split.gap_ms), 32, LIME, "right")
        canvas.text((1888, 66), "s", 22, SLATE, kind="medium", align="right")

    def _driver(self, canvas, drive, time_ms):
        left = layout.DRIVERS_X[drive.number - 1]
        passed = [event for event in drive.run.checkpoints if event.time_ms <= time_ms]
        if passed:
            right = canvas.text((left + 784, 981), "s", 20, SLATE, kind="medium", align="right")
            time = telemetry.seconds(passed[-1].time_ms, 2)
            right += 6 + canvas.number((left + 778 - right, 981), time, 24, align="right")
            canvas.text(
                (left + 764 - right, 981),
                passed[-1].name.upper(),
                18,
                SLATE,
                150,
                "medium",
                "right",
            )
        if drive.has_ended(time_ms):
            canvas.text((left + 116, 1021), "RESULT", 18, SLATE, kind="medium")
            canvas.text((left + 116, 1060), OUTCOMES[drive.run.outcome], 34, width=270)
            canvas.text((left + 408, 1060), "at", 24, SLATE, kind="medium")
            time = telemetry.seconds(drive.run.elapsed_ms, 2)
            self._quantity(canvas, (left + 444, 1060), time, "s", 32)
            return
        canvas.text((left + 116, 1021), "SPEED", 18, SLATE, kind="medium")
        self._quantity(canvas, (left + 116, 1060), f"{drive.speed[time_ms] * 3.6:4.1f}", "km/h")
        acceleration = drive.acceleration(time_ms)
        if acceleration is None:
            canvas.text((left + 330, 1021), "SPEED CONTROL", 18, SLATE, 250, "medium")
            canvas.text((left + 330, 1060), "FIXED SPEED", 28, SLATE, 250)
            return
        text, word = telemetry.acceleration_text(acceleration)
        canvas.text((left + 330, 1021), word, 18, SLATE, 250, "medium")
        end = left + 330 + self._quantity(canvas, (left + 330, 1060), f"{text:>4}", "m/s")
        canvas.text((end + 2, 1049), "2", 14, SLATE, kind="medium")
        # Both ways to the same scale, up to the hardest braking.
        middle = left + 540
        canvas.box(middle - 44, 1044, middle + 44, 1052, RULE)
        reach = max(-44, min(44, round(acceleration / 8 * 44)))
        if reach:
            canvas.box(middle + min(reach, 0), 1040, middle + max(reach, 0), 1056, IVORY)
        canvas.box(middle - 1, 1036, middle + 1, 1060, SLATE)

    def _quantity(self, canvas, place, number, unit, size=34, color=IVORY):
        """A number with its unit. Returns how wide both are."""
        width = canvas.number(place, number, size, color) + size * 0.25
        return width + canvas.text(
            (place[0] + width, place[1]), unit, round(size * 0.65), SLATE, kind="medium"
        )

    # The results

    def results(self):
        image = Image.new("RGB", (layout.WIDTH, layout.HEIGHT), INK)
        canvas = Canvas(image, self.fonts)
        self._masthead(canvas)
        canvas.text((1888, 60), "RESULTS", 40, align="right")
        columns = (440, 920)
        for drive, left in zip(self.recording.drives, columns):
            color = DRIVERS[drive.number - 1]
            canvas.box(left, 214, left + 450, 218, color)
            shift = self._chip(canvas, drive.number, left, 188, 32)
            canvas.text((left + shift + 18, 188), self.names[drive.number - 1], 38, width=360)
        canvas.text((1856, 188), "DIFFERENCE", 22, SLATE, kind="medium", align="right")
        canvas.box(1400, 214, 1856, 218, RULE)

        splits = self.recording.splits
        rows = len(splits) + 3
        height = 616 / max(rows, 6)
        y = 218 + height * 0.62
        for number, draw in enumerate(
            [self._result_row, *splits, self._clearance_row, self._delay_row]
        ):
            if number:
                line = round(y - height * 0.62)
                canvas.box(64, line, 1856, line + 1, RULE)
            if isinstance(draw, telemetry.Split):
                self._split_row(canvas, columns, y, draw)
            else:
                draw(canvas, columns, y)
            y += height
        canvas.polygon([(76, 890), (88, 890), (68, 950), (56, 950)], LIME)
        canvas.text((112, 935), self.verdict(), 46, width=1744)
        canvas.text(
            (64, 1030),
            "Two independent simulated drives of the same course. Times are recorded to 1 ms.",
            24,
            SLATE,
            1792,
            "medium",
        )
        return image

    def verdict(self):
        """The comparison of the finishes in one line. Only a finish counts."""
        finishers = [drive for drive in self.recording.drives if drive.run.outcome == "finish"]
        if not finishers:
            return "Neither drive finished"
        labels = [f"{drive.number:02} {self.names[drive.number - 1]}" for drive in finishers]
        if len(finishers) == 1:
            return f"Only {labels[0]} finished"
        split = self.recording.splits[-1]
        if split.first is None:
            return f"A tie: both finished in {telemetry.seconds(split.times[0])} s"
        gap = telemetry.seconds(split.gap_ms)
        return f"{labels[split.first - 1]} finished {gap} s sooner"

    def _label(self, canvas, y, text):
        canvas.text((64, y), text, 24, SLATE, 350, "medium")

    def _result_row(self, canvas, columns, y):
        self._label(canvas, y, "RESULT")
        for drive, left in zip(self.recording.drives, columns):
            canvas.text((left, y), OUTCOMES[drive.run.outcome], 32, width=260)
            time = telemetry.seconds(drive.run.elapsed_ms)
            self._right_quantity(canvas, (left + 450, y), time, "s", 32)

    def _split_row(self, canvas, columns, y, split):
        self._label(canvas, y, split.gate.upper())
        for time, left in zip(split.times, columns):
            if time is None:
                canvas.text((left + 450, y), "NOT REACHED", 26, SLATE, kind="medium", align="right")
            else:
                self._right_quantity(canvas, (left + 450, y), telemetry.seconds(time), "s", 32)
        if not split.is_common:
            return
        if split.first is None:
            canvas.text((1856, y), "TIE", 30, align="right")
            return
        self._chip(canvas, split.first, 1428, y, 26)
        canvas.text((1500, y), "FIRST BY", 26, SLATE, kind="medium")
        self._right_quantity(canvas, (1856, y), telemetry.seconds(split.gap_ms), "s", 32, LIME)

    def _clearance_row(self, canvas, columns, y):
        self._label(canvas, y, "LOWEST CLEARANCE")
        for drive, left in zip(self.recording.drives, columns):
            number, unit = telemetry.clearance_text(drive.min_clearance).split()
            self._quantity(canvas, (left, y), number, unit, 32)
            time = telemetry.seconds(drive.min_clearance_ms)
            width = self._right_quantity(canvas, (left + 450, y), time, "s", 26, SLATE)
            canvas.text((left + 440 - width, y), "at", 22, SLATE, kind="medium", align="right")

    def _delay_row(self, canvas, columns, y):
        self._label(canvas, y, "STEERING DELAY")
        for drive, left in zip(self.recording.drives, columns):
            self._quantity(canvas, (left, y), str(drive.run.delay_ms), "ms", 32)

    def _right_quantity(self, canvas, place, number, unit, size, color=IVORY):
        """The same as `_quantity`, but it ends at the place."""
        x, y = place
        unit_size = round(size * 0.65)
        width = canvas.text((x, y), unit, unit_size, SLATE, kind="medium", align="right")
        width += size * 0.25
        return width + canvas.number((x - width, y), number, size, color, "right")


class SteeringArtwork:
    """The replay of one steering request, from the request to the tick that applies it."""

    PLAN = (40, 128, 940, 900)
    PLOT = (1090, 470, 1856, 800)
    PIXELS_PER_METRE = 74
    AHEAD = 5.0

    def __init__(self, artwork, example):
        self.artwork = artwork
        self.example = example
        self.drive = example.drive
        self.color = DRIVERS[self.drive.number - 1]
        run = self.drive.run
        start, end = (
            (run.x[time], run.y[time]) for time in (example.request_ms, example.applied_ms)
        )
        self._center = (start[0] + end[0]) / 2, (start[1] + end[1]) / 2
        self._path = [
            self._plan((run.x[time], run.y[time]))
            for time in range(example.request_ms, example.applied_ms + 1)
        ]
        # The plot begins a little before the request and has as much room after the end.
        margin = max(20, -(-run.delay_ms // 50) * 10)
        self._first = max(example.request_ms - margin, 0)
        self._last = example.applied_ms + margin
        ticks = range(self._first // 10, example.applied_ms // 10 + 1)
        shown = [
            column[tick] for column in (self.drive.requested, self.drive.applied) for tick in ticks
        ]
        highest = min(max(map(abs, shown)), telemetry.MAX_CURVATURE)
        self._reach = next(
            reach for reach in (0.01, 0.025, 0.05, 0.1, telemetry.MAX_CURVATURE) if reach >= highest
        )
        self._is_cut = any(abs(curvature) > self._reach for curvature in shown)
        self._background = self._draw_background()

    def step(self, waited_ms):
        """The state so many milliseconds after the request, up to the delay."""
        example, drive = self.example, self.drive
        time_ms = example.request_ms + waited_ms
        tick = time_ms // telemetry.TICK_MS
        requested, applied = drive.requested[tick], drive.applied[tick]
        has_arrived = time_ms == example.applied_ms
        image = self._background.copy()
        canvas = Canvas(image, self.artwork.fonts)
        canvas.number((960, 65), telemetry.seconds(time_ms, 2), 46, align="middle")

        self._draw_plan(canvas, waited_ms, applied)
        self._draw_plot(canvas, time_ms, has_arrived)

        digits = len(str(drive.run.delay_ms))
        canvas.number((1000, 282), f"{waited_ms:{digits}}", 56, LIME)
        distance = drive.distance(example.request_ms, time_ms)
        number, unit = telemetry.distance_text(distance).split()
        self.artwork._quantity(canvas, (1530, 282), number, unit, 56)
        for y, color, curvature in (
            (908, LIME, example.requested),
            (958, IVORY, requested),
            (1008, self.color, applied),
        ):
            canvas.text((1560, y), telemetry.direction(curvature), 26, color, 120)
            text = telemetry.curvature_text(curvature)
            canvas.number((1810, y), text, 28, color, "right")
        text = example.progress(waited_ms)
        canvas.text((1000, 352), text, 28, LIME if has_arrived else IVORY, 856)
        return image

    def _plan(self, point):
        left, top, right, bottom = self.PLAN
        return (
            (left + right) / 2 + (point[0] - self._center[0]) * self.PIXELS_PER_METRE,
            (top + bottom) / 2 - (point[1] - self._center[1]) * self.PIXELS_PER_METRE,
        )

    def _place(self, time_ms, curvature):
        """A point of the plot. What is beyond the scale lies on its border."""
        left, top, right, bottom = self.PLOT
        part = max(-1.0, min(1.0, curvature / self._reach))
        return (
            left + (right - left) * (time_ms - self._first) / (self._last - self._first),
            (top + bottom) / 2 - part * ((bottom - top) / 2 - 14),
        )

    def _draw_background(self):
        example, run = self.example, self.drive.run
        image = Image.new("RGB", (layout.WIDTH, layout.HEIGHT), INK)
        canvas = Canvas(image, self.artwork.fonts)
        self.artwork._masthead(canvas, "STEERING REPLAY", "REQUEST AND EFFECT")
        canvas.text((960, 23), "TIME IN THE DRIVE", 16, SLATE, kind="medium", align="middle")
        canvas.polygon([(902, 74), (1022, 74), (1018, 79), (898, 79)], LIME)
        canvas.text((1888, 60), "20x SLOW MOTION", 34, align="right")
        self._draw_road(canvas)

        shift = self.artwork._chip(canvas, self.drive.number, 1000, 164, 32)
        canvas.text((1018 + shift, 164), self.artwork.names[self.drive.number - 1], 38, width=380)
        canvas.text((1590, 163), "REQUEST AT", 20, SLATE, 150, "medium", "right")
        self.artwork._right_quantity(
            canvas, (1856, 164), telemetry.seconds(example.request_ms, 2), "s", 34, LIME
        )
        canvas.box(1000, 188, 1856, 190, self.color)
        canvas.text((1000, 220), "WAITED", 20, SLATE, kind="medium")
        canvas.text((1124, 282), "of", 28, SLATE, kind="medium")
        self.artwork._quantity(canvas, (1168, 282), str(run.delay_ms), "ms", 56)
        canvas.text((1530, 220), "TRAVELLED, ABOUT", 20, SLATE, 326, "medium")

        left, top, right, bottom = self.PLOT
        canvas.text((1000, 416), "CURVATURE IN 1/m OVER TIME IN s", 20, SLATE, 856, "medium")
        canvas.box(left, top, right, bottom, SURFACE)
        for part, word in ((1, "LEFT"), (0, None), (-1, "RIGHT")):
            _, y = self._place(self._first, part * self._reach)
            canvas.box(left, round(y), right, round(y) + 1, RULE)
            label = f"{part * self._reach:+g}" if part else "0"
            canvas.text((left - 12, y + 7), label, 20, SLATE, 78, "medium", "right")
            if word:
                canvas.text((left - 12, y + part * 26 + 7), word, 20, IVORY, 78, "medium", "right")
        for time_ms, align in ((example.request_ms, "middle"), (example.applied_ms, "middle")):
            x, _ = self._place(time_ms, 0)
            canvas.box(round(x), top, round(x) + 1, bottom + 6, SLATE)
            canvas.number((x, bottom + 30), telemetry.seconds(time_ms, 2), 20, SLATE, align)
        for y, color, words in (
            (908, LIME, "THIS REQUEST"),
            (958, IVORY, "NEWEST REQUEST"),
            (1008, self.color, "APPLIED NOW"),
        ):
            canvas.line([(1004, y - 9), (1034, y - 9)], 6, color)
            canvas.text((1056, y), words, 24, SLATE, 480, "medium")
            canvas.text((1822, y), "1/m", 20, SLATE, kind="medium")
        note = "The delay decides when a request takes effect, the limits how much of it."
        if self._is_cut:
            note += f" Requests beyond {self._reach:g} 1/m are drawn at the border."
        canvas.text((1000, 1052), note, 20, SLATE, 856, "medium")

        canvas.ring((58, 940), 10, 4, LIME)
        canvas.text((84, 948), "Vehicle at the request", 22, SLATE, 330, "medium")
        canvas.ring((458, 940), 12, 4, self.color)
        canvas.text((484, 948), "Vehicle now, to scale with the road", 22, SLATE, 440, "medium")
        canvas.line([(46, 990), (72, 990)], 8, LIME)
        legend = "Where this request steers"
        if example.is_beyond_drawing:
            most = f"{telemetry.MAX_CURVATURE:g} 1/m"
            legend = f"This request, drawn at {most}"
            note = f"This request is beyond {most}, the most that this plan draws."
            canvas.text((40, 116), f"{note} Its line shows {most}.", 22, LIME, 900, "medium")
        canvas.text((84, 998), legend, 22, SLATE, 330, "medium")
        canvas.line([(446, 990), (472, 990)], 5, self.color)
        canvas.text((484, 998), "Where the applied curvature steers", 22, SLATE, 440, "medium")
        note = f"Plan from above. The lines ahead show {self.AHEAD:g} m at a constant curvature."
        canvas.text((40, 1052), note, 20, SLATE, 900, "medium")
        return image

    def _draw_road(self, canvas):
        road = self.artwork.recording.replay.road
        left, right, center = list(road.left), list(road.right), list(road.center)
        if not road.closed:
            # The road of the simulation goes on straight at both ends.
            for line in (left, right, center):
                for end, before, place in ((0, 1, 0), (-1, -2, len(line) + 1)):
                    (x, y), (u, v) = line[end], line[before]
                    far = 40 / math.dist((x, y), (u, v))
                    line.insert(place, (x + (x - u) * far, y + (y - v) * far))
        left, right, center = (
            [self._plan(point) for point in line] for line in (left, right, center)
        )
        canvas.box(*self.PLAN, SURFACE)
        canvas.polygon(left + right[::-1], ROAD, self.PLAN)
        canvas.line(center, 1.5, RULE, self.PLAN)
        for line in (left, right):
            canvas.line(line, 3, IVORY, self.PLAN)

    def _draw_plan(self, canvas, waited_ms, applied):
        run, time_ms = self.drive.run, self.example.request_ms + waited_ms
        x, y, heading = run.x[time_ms], run.y[time_ms], run.heading[time_ms]
        radius = self.artwork.recording.replay.disk_radius * self.PIXELS_PER_METRE
        here = self._path[waited_ms]
        for curvature, width, color in (
            (self.example.requested, 13, LIME),
            (applied, 5, self.color),
        ):
            canvas.line(
                [self._plan(point) for point in arc(x, y, heading, curvature, self.AHEAD)],
                width,
                color,
                self.PLAN,
            )
        canvas.ring(here, radius, 5, self.color, self.PLAN)
        if waited_ms:
            canvas.line(self._path[: waited_ms + 1], 4, IVORY, self.PLAN)
        canvas.ring(self._path[0], 11, 5, LIME, self.PLAN)
        # An arrowhead for the vehicle itself, along its heading.
        forward = math.cos(heading), -math.sin(heading)
        corners = [(26, 0), (-14, 15), (-7, 0), (-14, -15)]
        canvas.polygon(
            [
                (
                    here[0] + a * forward[0] - b * forward[1],
                    here[1] + a * forward[1] + b * forward[0],
                )
                for a, b in corners
            ],
            self.color,
            self.PLAN,
        )

    def _draw_plot(self, canvas, time_ms, has_arrived):
        example, drive = self.example, self.drive
        for column, width, color in (
            (drive.requested, 4, IVORY),
            (drive.applied, 6, self.color),
        ):
            points, start = [], self._first
            while start <= time_ms:
                tick = start // telemetry.TICK_MS
                end = min((tick + 1) * telemetry.TICK_MS, time_ms)
                points += [self._place(start, column[tick]), self._place(end, column[tick])]
                start = (tick + 1) * telemetry.TICK_MS
            canvas.line(points, width, color, self.PLOT)
        start = self._place(example.request_ms, example.requested)
        head = self._place(time_ms, example.requested)
        canvas.line([start, head], 4, LIME, self.PLOT)
        if has_arrived:
            # Down from what was asked for to what the limits leave.
            canvas.line([head, self._place(time_ms, example.applied)], 4, LIME, self.PLOT)
            head = self._place(time_ms, example.applied)
        canvas.dot(start, 7, LIME)
        x, y = head
        canvas.polygon([(x, y - 14), (x + 14, y), (x, y + 14), (x - 14, y)], INK)
        canvas.polygon([(x, y - 11), (x + 11, y), (x, y + 11), (x - 11, y)], LIME)


def arc(x, y, heading, curvature, length, steps=40):
    """Points along a constant curvature. More than the vehicle can do is drawn as the most."""
    curvature = max(-telemetry.MAX_CURVATURE, min(telemetry.MAX_CURVATURE, curvature))
    points = []
    for i in range(steps + 1):
        s = length * i / steps
        half = s * curvature / 2
        chord = s * math.sin(half) / half if abs(half) > 1e-9 else s
        points.append((x + chord * math.cos(heading + half), y + chord * math.sin(heading + half)))
    return points
