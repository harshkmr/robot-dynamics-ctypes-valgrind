"""
frame_loader.py — Load PNG frame sequences from disk.

Expected naming convention:  frame_000.png, frame_001.png, ...
Frames are returned as a list of HxWx3 uint8 numpy arrays (RGB).
"""

from __future__ import annotations

import glob
import os
from typing import List

import numpy as np
from PIL import Image


def load_frames(frame_dir: str, pattern: str = "frame_*.png") -> List[np.ndarray]:
    """Load all PNG frames from *frame_dir*, sorted lexicographically.

    Parameters
    ----------
    frame_dir:
        Directory containing the frame images.
    pattern:
        Glob pattern used to match frame files (default ``"frame_*.png"``).

    Returns
    -------
    List[np.ndarray]
        Sorted list of H×W×3 uint8 arrays in RGB colour order.

    Raises
    ------
    FileNotFoundError
        If *frame_dir* does not exist or contains no matching files.
    """
    if not os.path.isdir(frame_dir):
        raise FileNotFoundError(f"Frame directory not found: {frame_dir!r}")

    paths = sorted(glob.glob(os.path.join(frame_dir, pattern)))
    if not paths:
        raise FileNotFoundError(
            f"No frames matching {pattern!r} found in {frame_dir!r}"
        )

    frames: List[np.ndarray] = []
    for p in paths:
        img = Image.open(p).convert("RGB")
        frames.append(np.array(img, dtype=np.uint8))

    return frames


def frame_count(frame_dir: str, pattern: str = "frame_*.png") -> int:
    """Return the number of matching frames without loading them."""
    return len(sorted(glob.glob(os.path.join(frame_dir, pattern))))
