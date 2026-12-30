"""Tests for v2.1 features: Kalman noisy-signal tracking and animation export."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotdyn.angle_extractor import estimate_velocities
from robotdyn.animation import animate_replay


def test_kalman_velocity_noisy_sine() -> None:
    """Kalman velocity estimator should track d/dt sin(2t) = 2*cos(2t) under noise."""
    rng = np.random.default_rng(42)
    dt = 0.01
    t = np.arange(100) * dt
    q1_noisy = np.sin(2.0 * t) + rng.normal(0.0, 0.002, size=len(t))
    q2_const = np.zeros_like(t)

    dq1, dq2 = estimate_velocities(q1_noisy, q2_const, dt)
    expected = 2.0 * np.cos(2.0 * t)

    # After initial 10-step convergence, RMSE should be small
    rmse = float(np.sqrt(np.mean((dq1[10:] - expected[10:]) ** 2)))
    assert rmse < 0.25, f"Kalman velocity RMSE too high: {rmse:.4f}"
    assert np.max(np.abs(dq2)) < 1e-9


def test_animation_gif_export(tmp_path: Path) -> None:
    """animate_replay should export a non-empty GIF file when save_path is set."""
    out_gif = tmp_path / "test_replay.gif"
    animate_replay(
        frame_dir="test_data/frames",
        golden_dir="test_data/golden",
        dt=0.01,
        variant="fixed",
        save_path=str(out_gif),
    )
    assert out_gif.exists()
    assert out_gif.stat().st_size > 1000
