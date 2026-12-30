"""
angle_extractor.py — Extract joint angles from rendered two-link arm frames.

Marker colour convention:
    Base joint     — RED   circle at the shoulder pivot
    Elbow joint    — GREEN circle at the elbow pivot
    End-effector   — BLUE  circle at the tip

Computer Vision (v2):
    Uses OpenCV (cv2) HSV colour segmentation, contour extraction, and
    minimum enclosing circle fitting for sub-pixel marker localisation.

Velocity estimation (v2):
    Uses a discrete-time 2-state (position, velocity) Kalman Filter on each
    unwrapped joint angle sequence to smooth pixel-quantisation noise and
    estimate joint velocities (dq1, dq2) without Savitzky-Golay edge artefacts.
"""

from __future__ import annotations

from typing import Dict, List, Tuple

import cv2
import numpy as np


# ---------------------------------------------------------------------------
# HSV colour thresholds (OpenCV H: 0-179, S: 0-255, V: 0-255)
# ---------------------------------------------------------------------------
_HSV_MARKERS: Dict[str, List[Tuple[np.ndarray, np.ndarray]]] = {
    # Red wraps around H=0 / H=180 in OpenCV HSV
    "base": [
        (np.array([0, 120, 100], dtype=np.uint8), np.array([12, 255, 255], dtype=np.uint8)),
        (np.array([168, 120, 100], dtype=np.uint8), np.array([179, 255, 255], dtype=np.uint8)),
    ],
    "elbow": [
        (np.array([40, 120, 100], dtype=np.uint8), np.array([85, 255, 255], dtype=np.uint8)),
    ],
    "tip": [
        (np.array([100, 120, 100], dtype=np.uint8), np.array([135, 255, 255], dtype=np.uint8)),
    ],
}


def _find_marker_centroid_hsv(
    hsv_frame: np.ndarray,
    ranges: List[Tuple[np.ndarray, np.ndarray]],
    name: str,
) -> Tuple[float, float]:
    """Return sub-pixel (x, y) centre of the largest contour in HSV ranges."""
    mask = np.zeros(hsv_frame.shape[:2], dtype=np.uint8)
    for lo, hi in ranges:
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv_frame, lo, hi))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise ValueError(
            f"Colour marker '{name}' not found in HSV space. "
            "Check render colours or threshold ranges."
        )

    largest = max(contours, key=cv2.contourArea)
    (cx, cy), _radius = cv2.minEnclosingCircle(largest)
    return float(cx), float(cy)


def extract_angles(
    frames: List[np.ndarray],
) -> Tuple[np.ndarray, np.ndarray]:
    """Extract (q1, q2) joint angles from each frame using OpenCV HSV + contours.

    Parameters
    ----------
    frames:
        Sequence of HxWx3 uint8 RGB arrays.

    Returns
    -------
    q1, q2 : np.ndarray, shape (N,)
        Unwrapped joint angles in radians.
    """
    q1_raw: List[float] = []
    q2_raw: List[float] = []

    for frame in frames:
        hsv = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)
        base  = _find_marker_centroid_hsv(hsv, _HSV_MARKERS["base"],  "base")
        elbow = _find_marker_centroid_hsv(hsv, _HSV_MARKERS["elbow"], "elbow")
        tip   = _find_marker_centroid_hsv(hsv, _HSV_MARKERS["tip"],   "tip")

        # Link-1 vector (image coords -> physics coords: flip y)
        dx1 = elbow[0] - base[0]
        dy1 = -(elbow[1] - base[1])
        q1_raw.append(float(np.arctan2(dy1, dx1)))

        # Link-2 absolute angle, then relative
        dx2 = tip[0] - elbow[0]
        dy2 = -(tip[1] - elbow[1])
        abs2 = float(np.arctan2(dy2, dx2))
        q2_raw.append(abs2 - q1_raw[-1])

    q1 = np.unwrap(np.array(q1_raw, dtype=np.float64))
    q2 = np.unwrap(np.array(q2_raw, dtype=np.float64))
    return q1, q2


def _kalman_velocity_1d(
    q: np.ndarray,
    dt: float,
    process_var: float = 50.0,
    meas_var: float = 1e-4,
) -> np.ndarray:
    """Estimate velocity dq/dt from a 1-D angle sequence using a Kalman Filter.

    State vector: x = [angle, angular_velocity]^T.
    """
    n = len(q)
    if n == 0:
        return np.array([], dtype=np.float64)
    if n == 1:
        return np.array([0.0], dtype=np.float64)

    F = np.array([[1.0, dt], [0.0, 1.0]], dtype=np.float64)
    H = np.array([[1.0, 0.0]], dtype=np.float64)

    # Constant-acceleration process noise covariance
    G = np.array([[0.5 * dt * dt], [dt]], dtype=np.float64)
    Q = (G @ G.T) * process_var
    R = np.array([[meas_var]], dtype=np.float64)

    v0 = float((q[1] - q[0]) / dt)
    x = np.array([[float(q[0])], [v0]], dtype=np.float64)
    P = np.diag([meas_var, 1.0])

    dq = np.zeros(n, dtype=np.float64)
    dq[0] = v0

    for k in range(1, n):
        # Predict
        x = F @ x
        P = F @ P @ F.T + Q

        # Update
        y = float(q[k]) - (H @ x)[0, 0]
        S = (H @ P @ H.T + R)[0, 0]
        K = (P @ H.T) / S
        x = x + K * y
        P = (np.eye(2) - K @ H) @ P

        dq[k] = x[1, 0]

    return dq


def estimate_velocities(
    q1: np.ndarray,
    q2: np.ndarray,
    dt: float,
    window_length: int = 7,
    polyorder: int = 3,
) -> Tuple[np.ndarray, np.ndarray]:
    """Estimate joint velocities via discrete Kalman filtering.

    Parameters
    ----------
    q1, q2 : np.ndarray
        Unwrapped joint angle sequences.
    dt : float
        Sampling interval (seconds).
    window_length, polyorder : int
        Kept for backward-compatible signature.

    Returns
    -------
    dq1, dq2 : np.ndarray, shape (N,)
        Estimated angular velocities in rad/s.
    """
    _ = (window_length, polyorder)
    dq1 = _kalman_velocity_1d(np.asarray(q1, dtype=np.float64), dt)
    dq2 = _kalman_velocity_1d(np.asarray(q2, dtype=np.float64), dt)
    return dq1, dq2
