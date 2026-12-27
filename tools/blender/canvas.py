"""Smooth shapes and bounded text on a Pillow image, for the broadcast only."""

import functools
import math

from PIL import Image, ImageDraw, ImageFont, features

INK = "#0c1015"
IVORY = "#f7f9f8"
SLATE = "#afbac3"
RULE = "#35404b"
LIME = "#e1fa60"
DRIVERS = ("#56dbff", "#ff884a")

# Text may shrink to this part of its size to fit, and then it is refused.
SMALLEST = 0.55
# Every pixel of a shape is the mean of 4 x 4.
FINE = 4
NARROW = ".,:"

# Part of macOS, each with the name of the face in it.
_AVENIR = "/System/Library/Fonts/Avenir Next.ttc"
_MENLO = "/System/Library/Fonts/Menlo.ttc"
_MACOS = {"bold": (_AVENIR, "Bold"), "medium": (_AVENIR, "Demi Bold"), "digits": (_MENLO, "Bold")}


class Fonts:
    """The faces for names, for labels and for numbers.

    With `builtin` they are all the one that Pillow brings along. It has a single weight, so
    an outline makes it heavier.
    """

    def __init__(self, builtin=False):
        if not features.check("freetype2"):
            raise RuntimeError("this Pillow has no FreeType, which it needs to draw text")
        found = {} if builtin else {kind: _face(*place) for kind, place in _MACOS.items()}
        self._faces = found if found and all(found.values()) else None
        self.name = "Avenir Next and Menlo" if self._faces else "the font that Pillow has built in"

    @functools.cache
    def get(self, kind, size):
        """A font and the width of the outline to draw it with."""
        if self._faces:
            path, index = self._faces[kind]
            return ImageFont.truetype(path, size, index=index), 0
        return ImageFont.load_default(size), {"bold": 0.028, "medium": 0.01, "digits": 0.016}[
            kind
        ] * size

    @functools.cache
    def cell(self, size):
        """The width that every digit gets, so that a number never moves as it changes."""
        font, stroke = self.get("digits", size)
        return max(map(font.getlength, "0123456789")) + stroke


def _face(path, style):
    """The path and the place of a style in a collection of fonts, or None."""
    for index in range(32):
        try:
            if ImageFont.truetype(path, 20, index=index).getname()[1] == style:
                return path, index
        except OSError:
            break
    return None


class Canvas:
    """Draws on an image. All positions are pixels and can have fractions."""

    def __init__(self, image, fonts):
        self.image = image
        self.fonts = fonts
        self._draw = ImageDraw.Draw(image)

    def text(self, place, text, size, color=IVORY, width=None, kind="bold", align="left"):
        """Text on a baseline. It gets smaller to fit into `width` and never goes beyond it."""
        size = self.fitted(text, size, width, kind)
        font, stroke = self.fonts.get(kind, size)
        x, y = place
        # The outline goes to both sides of the text.
        x += {"left": stroke, "middle": 0, "right": -stroke}[align]
        anchor = {"left": "ls", "middle": "ms", "right": "rs"}[align]
        self._draw.text((x, y), text, color, font, anchor, stroke_width=stroke)
        return self.length(text, size, kind)

    def fitted(self, text, size, width, kind="bold"):
        """The largest size up to `size` at which the text fits."""
        if width is None:
            return size
        for smaller in range(size, math.ceil(size * SMALLEST) - 1, -1):
            if self.length(text, smaller, kind) <= width:
                return smaller
        raise ValueError(f"{text!r} does not fit into {width} pixels")

    def length(self, text, size, kind="bold"):
        font, stroke = self.fonts.get(kind, size)
        return font.getlength(text) + 2 * stroke

    def number(self, place, text, size, color=IVORY, align="left"):
        """Digits in cells of one width. Numbers of the same form stay where they are."""
        font, stroke = self.fonts.get("digits", size)
        widths = [self._cell(char, size) for char in text]
        x, y = place
        x -= {"left": 0, "middle": sum(widths) / 2, "right": sum(widths)}[align]
        for char, width in zip(text, widths):
            self._draw.text((x + width / 2, y), char, color, font, "ms", stroke_width=stroke)
            x += width
        return sum(widths)

    def number_length(self, text, size):
        return sum(self._cell(char, size) for char in text)

    def _cell(self, char, size):
        return self.fonts.cell(size) * (0.55 if char in NARROW else 1)

    def box(self, left, top, right, bottom, color):
        """A rectangle between whole pixels."""
        self._draw.rectangle((left, top, right - 1, bottom - 1), color)

    def polygon(self, points, color, clip=None):
        self._shape(points, 0, color, clip, lambda draw, moved: draw.polygon(moved, 255))

    def line(self, points, width, color, clip=None):
        """A line with round corners and ends."""
        thick = max(round(width * FINE), 1)

        def draw(pen, moved):
            pen.line(moved, 255, thick, "curve")
            for x, y in (moved[0], moved[-1]):
                r = thick / 2
                pen.ellipse((x - r, y - r, x + r, y + r), 255)

        self._shape(points, width, color, clip, draw)

    def dot(self, center, radius, color, clip=None):
        self.ring(center, radius, radius, color, clip)

    def ring(self, center, radius, width, color, clip=None):
        """A circle. `radius` is that of its outer border."""

        def draw(pen, moved):
            ((x, y),) = moved
            for r, value in ((radius, 255), (radius - width, 0)):
                if r > 0:
                    r *= FINE
                    pen.ellipse((x - r, y - r, x + r, y + r), value)

        self._shape([center], radius, color, clip, draw)

    def _shape(self, points, reach, color, clip, draw):
        """Draws a mask of a shape on a finer grid, where it is and not elsewhere."""
        xs, ys = zip(*points)
        left, top, right, bottom = clip or (0, 0, *self.image.size)
        left = max(left, math.floor(min(xs) - reach) - 1)
        top = max(top, math.floor(min(ys) - reach) - 1)
        right = min(right, math.ceil(max(xs) + reach) + 1)
        bottom = min(bottom, math.ceil(max(ys) + reach) + 1)
        if left >= right or top >= bottom:
            return
        mask = Image.new("L", ((right - left) * FINE, (bottom - top) * FINE))
        draw(ImageDraw.Draw(mask), [((x - left) * FINE, (y - top) * FINE) for x, y in points])
        mask = mask.reduce(FINE)
        self.image.paste(color, (left, top, right, bottom), mask)
