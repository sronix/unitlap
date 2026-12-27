import json
import os
import struct
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest import mock

import replay
import sequence
from documents import document, encoded, run


def chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))


def png(shade, size=(960, 1080)):
    """A whole gray image, which is small because it has only one shade."""
    rows = (b"\0" + bytes([shade, shade, shade]) * size[0]) * size[1]
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", *size, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(rows, 1))
        + chunk(b"IEND", b"")
    )


def no_links(active=True):
    """What a file system like exFAT does, which says so only if the name is free."""
    link = os.link

    def refuse(source, target):
        if active and not os.path.lexists(target):
            raise OSError(45, "Operation not supported")
        link(source, target)

    return mock.patch.object(os, "link", refuse)


class Frames(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.export = encoded(
            document(runs=[run(False, "exit", 45, 5.0), run(False, "exit", 60, 5.0)])
        )
        self.replay = replay.parse(self.export)
        self.digests = [[], []]
        for index in range(2):
            (self.directory / f"frames_{index + 1}").mkdir()
            for frame in range(1, 5):
                data = png(100 * index + frame)
                self.path(index, frame).write_bytes(data)
                self.digests[index].append(sequence.digest(data))
        sequence.write_manifest(self.directory, self.replay.sha256, self.digests)

    def path(self, index, frame):
        return self.directory / sequence.name(index, frame)

    def read_all(self, **options):
        frames = sequence.Sequence(self.directory, self.replay, **options)
        for index in range(2):
            for frame in range(1, frames.length + 1):
                frames.read(index, frame)
        return frames

    def refused(self, expected, **options):
        with self.assertRaisesRegex(sequence.BadSequence, expected):
            self.read_all(**options)

    def test_what_the_renderer_wrote_is_accepted(self):
        for allowed in (False, True):
            self.assertTrue(self.read_all(allow_unverified=allowed).is_verified)
        self.assertFalse((self.directory / f"{sequence.MANIFEST}.part").exists())

    def test_the_manifest_has_no_paths(self):
        text = (self.directory / sequence.MANIFEST).read_text()
        self.assertNotIn("/", text)
        self.assertNotIn(".png", text)

    def test_one_changed_frame_is_found_and_the_message_says_what_to_do(self):
        self.path(1, 3).write_bytes(png(50))
        for allowed in (False, True):
            self.refused("frames_2/0003.png is not the image .*README", allow_unverified=allowed)

    def test_swapped_frames_are_found(self):
        for a, b in (((0, 1), (0, 2)), ((0, 4), (1, 4))):
            one, other = self.path(*a), self.path(*b)
            first, second = one.read_bytes(), other.read_bytes()
            one.write_bytes(second)
            other.write_bytes(first)
            self.refused("is not the image")
            one.write_bytes(first)
            other.write_bytes(second)
        self.read_all()

    def test_another_export_is_refused_even_if_only_its_spaces_differ(self):
        self.replay = replay.parse(self.export + b"\n")
        self.refused("another export")

    def test_a_missing_or_an_additional_frame(self):
        extra = self.path(0, 5)
        extra.write_bytes(png(1))
        self.refused("frames_1 has '0005.png'")
        extra.unlink()
        self.path(1, 2).unlink()
        for allowed in (False, True):
            self.refused(
                "frames_2 lacks 1 of its 4 frames, first 0002.png", allow_unverified=allowed
            )

    def test_a_manifest_of_another_length(self):
        self.digests[1].append("0" * 64)
        (self.directory / sequence.MANIFEST).unlink()
        sequence.write_manifest(self.directory, self.replay.sha256, self.digests)
        self.refused("5 frames of drive 2 and not 4")

    def test_no_manifest_needs_permission(self):
        (self.directory / sequence.MANIFEST).unlink()
        self.refused("--unverified-frames")
        self.assertFalse(self.read_all(allow_unverified=True).is_verified)
        self.path(0, 1).write_bytes(png(1, (1080, 960)))
        self.refused("1080x960", allow_unverified=True)
        self.path(0, 1).write_bytes(png(1)[:-20])
        self.refused("not a complete PNG", allow_unverified=True)

    def test_a_damaged_image_is_found_without_a_manifest_too(self):
        (self.directory / sequence.MANIFEST).unlink()
        good, head, end = png(1), slice(None, 33), slice(-12, None)
        body = good[41:-16]
        checksum = bytearray(good)
        checksum[-13] ^= 1  # The last byte of the checksum of the pixels.
        rows = zlib.compress(zlib.decompress(body)[: 2881 * 500])
        for expected, data in (
            ("0002.png is damaged, a checksum", bytes(checksum)),
            ("0002.png is damaged, a checksum", good[:60] + b"\xff" + good[61:]),
            ("not have all of its pixels", good[head] + chunk(b"IDAT", rows) + good[end]),
            ("not have all of its pixels", good[head] + good[end]),
            ("not have all of its pixels", good[head] + chunk(b"IDAT", body[:-4]) + good[end]),
            ("0002.png is damaged: ", good[head] + chunk(b"IDAT", b"x" * 99) + good[end]),
            ("0002.png is damaged, a checksum", good[head] + b"\0\1" + good[end]),
            ("not an 8-bit RGB", good[:8] + chunk(b"IHDR", good[16:24] + bytes(5)) + good[33:]),
        ):
            self.path(0, 2).write_bytes(data)
            self.refused(expected, allow_unverified=True)
        self.path(0, 2).write_bytes(good)
        self.read_all(allow_unverified=True)

    def test_a_frame_that_changes_later_is_checked_again(self):
        (self.directory / sequence.MANIFEST).unlink()
        frames = self.read_all(allow_unverified=True)
        self.path(0, 1).write_bytes(png(1)[:-13] + b"\0" + png(1)[-12:])
        with self.assertRaisesRegex(sequence.BadSequence, "damaged"):
            frames.read(0, 1)

    def test_a_manifest_that_somebody_else_made_stays(self):
        path = self.directory / sequence.MANIFEST
        for links in (True, False):
            path.unlink()
            path.write_bytes(b"mine")
            (self.directory / f"{sequence.MANIFEST}.part").unlink(missing_ok=True)
            with no_links(not links), self.assertRaises(FileExistsError):
                sequence.write_manifest(self.directory, self.replay.sha256, self.digests)
            self.assertEqual(path.read_bytes(), b"mine")

    def test_a_link_that_leads_nowhere_is_not_replaced_either(self):
        path, absent = self.directory / sequence.MANIFEST, self.directory / "absent"
        path.unlink()
        path.symlink_to(absent)
        with self.assertRaisesRegex(FileExistsError, "frames.json has appeared"):
            sequence.write_manifest(self.directory, self.replay.sha256, self.digests)
        self.assertTrue(path.is_symlink())
        self.assertFalse(absent.exists())

    def test_a_file_system_without_links_gets_a_manifest(self):
        (self.directory / sequence.MANIFEST).unlink()
        with no_links():
            sequence.write_manifest(self.directory, self.replay.sha256, self.digests)
        self.assertTrue(self.read_all().is_verified)
        self.assertFalse((self.directory / f"{sequence.MANIFEST}.part").exists())

    def test_a_bad_manifest_is_never_ignored(self):
        path = self.directory / sequence.MANIFEST
        good = json.loads(path.read_text())
        for expected, content in (
            ("not valid JSON", "{"),
            ("not valid JSON", "[" * 200_000),
            ("not a manifest", "[]"),
            ("not a manifest", json.dumps(good | {"schema": "other"})),
            ("version", json.dumps(good | {"schema_version": 2})),
            ("version", json.dumps(good | {"schema_version": True})),
            ("digests", json.dumps(good | {"export_sha256": None})),
            ("digests", json.dumps(good | {"frames_sha256": [["x"], ["y"]]})),
            ("digests", json.dumps(good | {"frames_sha256": good["frames_sha256"][:1]})),
        ):
            path.write_text(content)
            self.refused(expected, allow_unverified=True)
        path.unlink()
        path.symlink_to(self.directory / "absent")
        with self.assertRaises(OSError):
            self.read_all(allow_unverified=True)

    def test_an_output_without_sequences(self):
        frames = self.directory / "previews only"
        frames.mkdir()
        with self.assertRaisesRegex(sequence.BadSequence, "--sequences"):
            sequence.Sequence(frames, self.replay)


if __name__ == "__main__":
    unittest.main()
