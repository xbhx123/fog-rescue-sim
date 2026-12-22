"""Tests for headless FPV JPEG extraction."""

from __future__ import annotations

from backend.bridge.fpv_replay import extract_jpeg_frames


def test_extract_jpeg_frames_handles_noise_and_partial_tail() -> None:
    buf = bytearray(b"noise\xff\xd8one\xff\xd9middle\xff\xd8two")
    assert extract_jpeg_frames(buf) == [b"\xff\xd8one\xff\xd9"]
    assert bytes(buf) == b"\xff\xd8two"

    buf.extend(b"\xff\xd9tail")
    assert extract_jpeg_frames(buf) == [b"\xff\xd8two\xff\xd9"]
    assert bytes(buf) == b"l"
