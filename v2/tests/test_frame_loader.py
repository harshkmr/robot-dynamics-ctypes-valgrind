"""
test_frame_loader.py — Unit tests for robotdyn.frame_loader.

These tests create minimal synthetic frames in a temp directory and verify
that load_frames() returns the correct number of arrays with the right shape.
"""

from __future__ import annotations

import os
import tempfile

import numpy as np
import pytest
from PIL import Image

import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robotdyn.frame_loader import load_frames, frame_count


@pytest.fixture()
def frame_dir(tmp_path):
    """Create 5 synthetic 64x48 RGB PNG frames."""
    for i in range(5):
        arr = np.zeros((48, 64, 3), dtype=np.uint8)
        arr[:, :, 0] = i * 50  # unique red channel per frame
        img = Image.fromarray(arr, "RGB")
        img.save(tmp_path / f"frame_{i:03d}.png")
    return str(tmp_path)


def test_load_frames_count(frame_dir):
    frames = load_frames(frame_dir)
    assert len(frames) == 5


def test_load_frames_shape(frame_dir):
    frames = load_frames(frame_dir)
    for f in frames:
        assert f.ndim == 3
        assert f.shape[2] == 3
        assert f.dtype == np.uint8


def test_load_frames_sorted(frame_dir):
    """Frames should be in lexicographic (= chronological) order."""
    frames = load_frames(frame_dir)
    # Red channel value increases per frame (0, 50, 100, 150, 200)
    red_vals = [f[0, 0, 0] for f in frames]
    assert red_vals == sorted(red_vals)


def test_load_frames_missing_dir():
    with pytest.raises(FileNotFoundError):
        load_frames("/nonexistent/path")


def test_load_frames_empty_dir(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_frames(str(tmp_path))


def test_frame_count(frame_dir):
    assert frame_count(frame_dir) == 5
