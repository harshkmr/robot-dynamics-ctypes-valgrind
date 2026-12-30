"""
angle_extractor.py — Extract joint angles from rendered two-link arm frames.

Marker colour convention (HSV ranges calibrated to the renderer):
    Base joint     — RED   circle at the shoulder pivot
    Elbow joint    — GREEN circle at the elbow pivot
    End-effector   — BLUE  circle at the tip

Coordinate transform:
    Image coords have (0,0) at top-left with +y downward.
    Physics coords have +y upward, so we negate the image-y delta.

    q1 = atan2( -(elbow_y - base_y),   elbow_x - base_x )
    q2 = atan2( -(tip_y   - elbow_y),  tip_x   - elbow_x ) - q1

Velocity estimation:
    Joint velocities (dq1, dq2) are estimated by Savitzky-Golay
    differentiation of the unwrapped angle sequences, giving smooth
    first-derivative estimates robust to marker-localisation noise.

    Requires scipy >= 1.11.
"""

from __future__ import annotations

from typing import List, Tuple

import numpy as np
from scipy.signal import savgol_filter


# ---------------------------------------------------------------------------
# Colour thresholds (RGB, uint8)
# ---------------------------------------------------------------------------
_MARKERS = {
    "base":  {"lo": np.array([180,   0,   0]), "hi": np.array([255,  80,  80])},
    "elbow": {"lo": np.array([  0, 160,   0]), "hi": np.array([ 80, 255,  80])},
    "tip":   {"lo": np.array([  0,   0, 180]), "hi": np.array([ 80,  80, 255])},
}


def _find_marker_centroid(
    frame: np.ndarray,
    lo: np.ndarray,
    hi: np.ndarray,
) -> Tuple[float, float]:
    """Return (x, y) centroid of pixels within [lo, hi] in RGB space.

    Raises
    ------
    ValueError
        If no pixels match the colour range.
    """
    mask = np.all((frame >= lo) & (frame <= hi), axis=2)
    ys, xs = np.where(mask)
    if len(xs) == 0:
        raise ValueError(
            f"Colour marker not found.  Range lo={lo}, hi={hi}.  "
            "Check render colours or threshold ranges."
        )
    return float(np.mean(xs)), float(np.mean(ys))


def extract_angles(
    frames: List[np.ndarray],
) -> Tuple[np.ndarray, np.ndarray]:
    """Extract (q1, q2) joint angles from each frame.

    Parameters
    ----------
    frames:
        Sequence of H×W×3 uint8 RGB arrays.

    Returns
    -------
    q1, q2 : np.ndarray, shape (N,)
        Joint angles in radians.  q1 is the shoulder (absolute from
        horizontal); q2 is the elbow angle relative to link 1.
        Both arrays are phase-unwrapped.
    """
    q1_raw: List[float] = []
    q2_raw: List[float] = []

    for frame in frames:
        base  = _find_marker_centroid(frame, _MARKERS["base"]["lo"],  _MARKERS["base"]["hi"])
        elbow = _find_marker_centroid(frame, _MARKERS["elbow"]["lo"], _MARKERS["elbow"]["hi"])
        tip   = _find_marker_centroid(frame, _MARKERS["tip"]["lo"],   _MARKERS["tip"]["hi"])

        # Link-1 vector (image coords → physics coords: flip y)
        dx1 = elbow[0] - base[0]
        dy1 = -(elbow[1] - base[1])
        q1_raw.append(float(np.arctan2(dy1, dx1)))

        # Link-2 absolute angle, then relative
        dx2 = tip[0] - elbow[0]
        dy2 = -(tip[1] - elbow[1])
        abs2 = float(np.arctan2(dy2, dx2))
        q2_raw.append(abs2 - q1_raw[-1])

    # Phase-unwrap to remove ±pi jumps across frames
    q1 = np.unwrap(np.array(q1_raw))
    q2 = np.unwrap(np.array(q2_raw))
    return q1, q2


def estimate_velocities(
    q1: np.ndarray,
    q2: np.ndarray,
    dt: float,
    window_length: int = 7,
    polyorder: int = 3,
) -> Tuple[np.ndarray, np.ndarray]:
    """Estimate joint velocities via Savitzky-Golay differentiation.

    Parameters
    ----------
    q1, q2 : np.ndarray
        Unwrapped joint angle sequences.
    dt : float
        Sampling interval (seconds).
    window_length : int
        S-G window length (must be odd, > polyorder).
    polyorder : int
        Polynomial order for the S-G filter.

    Returns
    -------
    dq1, dq2 : np.ndarray
        Estimated angular velocities (rad/s).
    """
    # Ensure window_length is odd
    wl = window_length if window_length % 2 == 1 else window_length + 1
    dq1 = savgol_filter(q1, wl, polyorder, deriv=1, delta=dt)
    dq2 = savgol_filter(q2, wl, polyorder, deriv=1, delta=dt)
    return dq1, dq2
