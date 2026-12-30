"""
test_angle_extractor.py — Tests for robotdyn.angle_extractor.

Creates synthetic frames with known marker positions and verifies that
extracted angles match expected values within a tolerance.
"""

from __future__ import annotations

import math
import os

import numpy as np
import pytest
from PIL import Image, ImageDraw

import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robotdyn.angle_extractor import extract_angles, estimate_velocities


W, H    = 400, 360
CX, CY  = W // 2, H // 2 + 30  # shift centre down so upward poses fit
SCALE   = 55   # pixels per metre (smaller = more of the arm fits on canvas)


def _world_to_img(wx, wy):
    return (int(CX + wx * SCALE), int(CY - wy * SCALE))


def make_frame(q1: float, q2: float, l1: float = 1.0, l2: float = 0.8) -> np.ndarray:
    """Create a minimal synthetic frame with coloured markers."""
    img = Image.new("RGB", (W, H), (20, 25, 35))
    draw = ImageDraw.Draw(img)

    base  = (0.0, 0.0)
    elbow = (l1 * math.cos(q1), l1 * math.sin(q1))
    tip   = (elbow[0] + l2 * math.cos(q1 + q2),
             elbow[1] + l2 * math.sin(q1 + q2))

    b_px = _world_to_img(*base)
    e_px = _world_to_img(*elbow)
    t_px = _world_to_img(*tip)

    r = 12
    draw.ellipse([b_px[0]-r, b_px[1]-r, b_px[0]+r, b_px[1]+r], fill=(220, 40, 40))
    draw.ellipse([e_px[0]-r, e_px[1]-r, e_px[0]+r, e_px[1]+r], fill=(50, 200, 60))
    draw.ellipse([t_px[0]-r, t_px[1]-r, t_px[0]+r, t_px[1]+r], fill=(50, 80, 220))

    return np.array(img)


@pytest.mark.parametrize("q1,q2", [
    (math.pi / 4, math.pi / 6),
    (math.pi / 2, 0.0),
    (0.0, -math.pi / 4),
    (-math.pi / 6, math.pi / 3),
])
def test_angle_extraction_accuracy(q1, q2):
    """Extracted angles should match ground-truth within 2 degrees."""
    frame = make_frame(q1, q2)
    q1_ext, q2_ext = extract_angles([frame])
    assert abs(q1_ext[0] - q1) < math.radians(2.0), (
        f"q1 error: got {math.degrees(q1_ext[0]):.2f}°, expected {math.degrees(q1):.2f}°"
    )
    assert abs(q2_ext[0] - q2) < math.radians(2.0), (
        f"q2 error: got {math.degrees(q2_ext[0]):.2f}°, expected {math.degrees(q2):.2f}°"
    )


def test_estimate_velocities_linear():
    """Linear angle sequence should give nearly constant velocity estimate."""
    dt = 0.01
    n  = 30
    # q1 increases linearly at 1 rad/s, q2 constant
    t  = np.arange(n) * dt
    q1 = 1.0 * t
    q2 = np.zeros(n)

    dq1, dq2 = estimate_velocities(q1, q2, dt)
    # Velocity should be ~1 rad/s everywhere
    assert np.all(np.abs(dq1[3:-3] - 1.0) < 0.05), "dq1 should be ~1 rad/s"
    assert np.all(np.abs(dq2[3:-3])         < 0.05), "dq2 should be ~0 rad/s"
