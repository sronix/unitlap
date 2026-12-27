"""The rendered frames on the disk, and the manifest that ties them to their export.

`render.py --sequences` writes both and `broadcast.py` reads them. Nothing here needs
Blender or another package.

The manifest has no paths. The names of the frames follow from their place in it, so it
cannot lead anywhere else. It finds mix-ups and edits. It does not prove who made a file.
"""

import contextlib
import hashlib
import json
import os
import re
import struct
import zlib

import framing

MANIFEST = "frames.json"
SCHEMA = "unitlap-frames"
VERSION = 1


class BadSequence(ValueError):
    """The frames cannot be used with the export. The message says why."""


def name(index, frame):
    """The place of a frame in the output of the renderer. Drives count from 0, frames from 1."""
    return f"frames_{index + 1}/{frame:04}.png"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def check_png(data, label):
    """Fails unless the bytes begin and end like a PNG of the right size."""
    if data[:8] != b"\x89PNG\r\n\x1a\n" or data[12:16] != b"IHDR" or data[-8:-4] != b"IEND":
        raise RuntimeError(f"{label} is not a complete PNG")
    size = struct.unpack(">II", data[16:24])
    if size != framing.PANEL:
        raise RuntimeError(f"{label} has {size[0]}x{size[1]} pixels and not {framing.PANEL}")


def check_content(data, label):
    """Fails unless every byte of a PNG is sound: its checksums, and pixels for the whole image.

    Pillow opens a file with a wrong checksum or without its last rows and says nothing.
    """
    chunks, at = [], 8
    while at < len(data):
        (length,) = struct.unpack(">I", data[at : at + 4].rjust(4, b"\xff"))
        kind, body = data[at + 4 : at + 8], data[at + 8 : at + 8 + length]
        checksum = data[at + 8 + length : at + 12 + length]
        if checksum != struct.pack(">I", zlib.crc32(kind + body)):
            raise RuntimeError(f"{label} is damaged, a checksum in it is wrong")
        chunks.append((kind, body))
        at += 12 + length
    # 8 bits for each of red, green and blue, and the rows in order.
    if chunks[0][0] != b"IHDR" or chunks[0][1][8:] != b"\x08\x02\0\0\0":
        raise RuntimeError(f"{label} is not an 8-bit RGB image like those of render.py")
    width, height = framing.PANEL
    size = height * (1 + 3 * width)
    pixels = zlib.decompressobj()
    try:
        # One byte more than there should be is enough to notice too many.
        found = len(pixels.decompress(b"".join(b for k, b in chunks if k == b"IDAT"), size + 1))
    except zlib.error as error:
        raise RuntimeError(f"{label} is damaged: {error}") from None
    if found != size or not pixels.eof:
        raise RuntimeError(f"{label} is damaged, it does not have all of its pixels")


def publish(part, path):
    """Gives a finished file its final name in one step, and never replaces another file."""
    try:
        os.link(part, path)
    except FileExistsError:
        raise FileExistsError(
            f"{path.name} has appeared in {path.parent} in the meantime. It stays as it is, "
            f"and the finished file is {part.name}"
        ) from None
    # The file has its name. A second one that cannot be removed does no harm.
    with contextlib.suppress(OSError):
        os.unlink(part)


def write_manifest(directory, export, frames):
    """Says which export the frames show. `frames` has the digests of each drive in order.

    It appears under its name only when it is complete, so an output without it is one
    that was not finished.
    """
    content = {
        "schema": SCHEMA,
        "schema_version": VERSION,
        "export_sha256": export,
        "frames_sha256": frames,
    }
    data = json.dumps(content, indent=1).encode() + b"\n"
    part, path = directory / f"{MANIFEST}.part", directory / MANIFEST
    _write_new(part, data)
    try:
        publish(part, path)
    except FileExistsError:
        raise
    except OSError:
        # Some file systems, like exFAT, have no links. This replaces nothing either, and a
        # manifest that breaks off is not valid JSON, so nothing accepts it.
        _write_new(path, data)
        with contextlib.suppress(OSError):
            os.unlink(part)


def _write_new(path, data):
    with open(path, "xb") as file:
        file.write(data)
        file.flush()
        os.fsync(file.fileno())


class Sequence:
    """Both sequences of an output directory, checked against an export."""

    def __init__(self, directory, replay, allow_unverified=False):
        """Checks the manifest and the names. `read` checks the content of each frame."""
        self.directory = directory
        self.length = replay.last_frame
        self._sound = set()
        for index in range(len(replay.runs)):
            if not (directory / name(index, 1)).parent.is_dir():
                raise BadSequence(
                    f"there is no directory {directory / name(index, 1).split('/')[0]}. "
                    "render.py makes the frames only with --sequences"
                )
        self.digests = self._manifest(replay.sha256, allow_unverified)
        for index in range(len(replay.runs)):
            self._check_names(index)

    @property
    def is_verified(self):
        return self.digests is not None

    def read(self, index, frame):
        """The bytes of a frame, only if they are sound and the ones that the renderer wrote."""
        label = name(index, frame)
        data = (self.directory / label).read_bytes()
        try:
            check_png(data, label)
        except RuntimeError as error:
            raise BadSequence(str(error)) from None
        found = digest(data)
        if self.digests is not None and found != self.digests[index][frame - 1]:
            raise BadSequence(
                f"{label} is not the image that render.py wrote there. Rendering a frame again or "
                "editing it makes the sequence unusable here. Use the original frames, or for a "
                'changed scene the ffmpeg command under "Make a video" in tools/blender/README.md'
            )
        # Takes a while, so the same bytes are not checked again when they are read again.
        if found not in self._sound:
            try:
                check_content(data, label)
            except RuntimeError as error:
                raise BadSequence(str(error)) from None
            self._sound.add(found)
        return data

    def _manifest(self, export, allow_unverified):
        path = self.directory / MANIFEST
        # Also a link that leads nowhere is there, and not a sequence from before the manifest.
        if not os.path.lexists(path):
            if allow_unverified:
                return None
            raise BadSequence(
                f"there is no {MANIFEST} in {self.directory}, so nothing shows that these frames "
                "belong to this export. Frames that an older render.py made and that nobody "
                "changed can be used with --unverified-frames"
            )
        try:
            content = json.loads(path.read_bytes())
        except (ValueError, RecursionError):
            raise BadSequence(f"{path} is not valid JSON") from None
        if not isinstance(content, dict) or content.get("schema") != SCHEMA:
            raise BadSequence(f"{path} is not a manifest of rendered frames")
        version = content.get("schema_version")
        if type(version) is not int or version != VERSION:
            raise BadSequence(f"{path} does not have version {VERSION}, the only one known here")
        digests = content.get("frames_sha256")
        if not (
            _is_digest(content.get("export_sha256"))
            and isinstance(digests, list)
            and len(digests) == 2
            and all(isinstance(drive, list) and all(map(_is_digest, drive)) for drive in digests)
        ):
            raise BadSequence(f"{path} does not have the digests of an export and of two drives")
        if content["export_sha256"] != export:
            raise BadSequence(
                f"the frames in {self.directory} were rendered from another export. Use the exact "
                "file that render.py was given, also with the drives in the same order"
            )
        for number, drive in enumerate(digests, 1):
            if len(drive) != self.length:
                raise BadSequence(
                    f"{path} has {len(drive)} frames of drive {number} and not {self.length}"
                )
        return digests

    def _check_names(self, index):
        folder = self.directory / f"frames_{index + 1}"
        there = {entry for entry in os.listdir(folder) if entry.lower().endswith(".png")}
        expected = [f"{frame:04}.png" for frame in range(1, self.length + 1)]
        if missing := [entry for entry in expected if entry not in there]:
            raise BadSequence(
                f"{folder.name} lacks {len(missing)} of its {self.length} frames, "
                f"first {missing[0]}"
            )
        if extra := sorted(there.difference(expected)):
            raise BadSequence(
                f"{folder.name} has {extra[0]!a}, which is not one of its {self.length} frames"
            )


def _is_digest(value):
    return isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value) is not None
