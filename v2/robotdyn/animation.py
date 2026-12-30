"""
animation.py — Real-time side-by-side replay animation for Robot Dynamics v2.

Left pane:
    Rendered PNG frames with the C-integrated two-link arm skeleton overlaid.
Right pane:
    Live-updating strip charts of joint angles (q1, q2) and trajectory error
    against the golden reference.

Usage:
    python3 -m robotdyn.animation
    ROBOTDYN_LIB=fixed python3 -m robotdyn.animation
    python3 -m robotdyn.animation --save replay.gif
"""

from __future__ import annotations

import argparse
import math
import os
from typing import Optional

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np

from robotdyn import ctypes_wrapper, frame_loader


# Must match scripts/generate_test_frames.py rendering geometry
_SCALE = 120.0
_L1 = 1.0
_L2 = 0.8


def _physics_to_pixel(x: float, y: float, cx: float, cy: float) -> tuple[float, float]:
    return cx + x * _SCALE, cy - y * _SCALE


def animate_replay(
    frame_dir: str = "test_data/frames",
    golden_dir: str = "test_data/golden",
    dt: float = 0.01,
    variant: Optional[str] = None,
    save_path: Optional[str] = None,
) -> None:
    """Run C integration and animate the frame sequence alongside live plots."""
    frames = frame_loader.load_frames(frame_dir)
    n = len(frames)
    h, w = frames[0].shape[:2]
    cx, cy = w / 2.0, h / 2.0 + 60.0

    torques_in = np.zeros((n, 2), dtype=np.float64)
    states, _torques = ctypes_wrapper.run_integration(
        q_init=np.array([math.pi / 2, math.pi / 6], dtype=np.float64),
        dq_init=np.array([0.0, 0.0], dtype=np.float64),
        torques_in=torques_in,
        dt=dt,
        variant=variant,
    )

    golden_traj = np.loadtxt(
        os.path.join(golden_dir, "golden_trajectory.csv"),
        delimiter=",",
        skiprows=1,
    )
    m = min(n, len(states), len(golden_traj))
    t = np.arange(m) * dt
    err = np.max(np.abs(states[:m, :2] - golden_traj[:m]), axis=1)

    fig, (ax_img, ax_err) = plt.subplots(1, 2, figsize=(12, 5))
    fig.suptitle(f"Robot Dynamics v2 Replay (variant={variant or os.environ.get('ROBOTDYN_LIB', 'buggy')})")

    im_artist = ax_img.imshow(frames[0])
    (skeleton_line,) = ax_img.plot([], [], "w--o", linewidth=2.5, markersize=6, label="C Integrator")
    ax_img.set_title("Rendered Frame + C Skeleton Overlay")
    ax_img.legend(loc="upper right")
    ax_img.axis("off")

    (line_q1,) = ax_err.plot([], [], label="q1 (C)", color="tab:blue")
    (line_g1,) = ax_err.plot([], [], "--", label="q1 (Golden)", color="tab:cyan")
    (line_err,) = ax_err.plot([], [], label="Max Error (rad)", color="tab:red")
    ax_err.set_xlim(0, t[-1])
    y_min = min(float(np.min(states[:m, 0])), float(np.min(golden_traj[:m, 0])), 0.0) - 0.3
    y_max = max(float(np.max(states[:m, 0])), float(np.max(golden_traj[:m, 0])), float(np.max(err))) + 0.3
    ax_err.set_ylim(y_min, y_max)
    ax_err.set_xlabel("Time (s)")
    ax_err.set_ylabel("Angle / Error (rad)")
    ax_err.set_title("Trajectory & Error")
    ax_err.legend(loc="upper right")
    ax_err.grid(True, alpha=0.3)

    def _update(i: int):
        im_artist.set_data(frames[i])
        q1_i, q2_i = states[i, 0], states[i, 1]
        x1, y1 = _L1 * math.cos(q1_i), _L1 * math.sin(q1_i)
        x2, y2 = x1 + _L2 * math.cos(q1_i + q2_i), y1 + _L2 * math.sin(q1_i + q2_i)
        px0, py0 = _physics_to_pixel(0.0, 0.0, cx, cy)
        px1, py1 = _physics_to_pixel(x1, y1, cx, cy)
        px2, py2 = _physics_to_pixel(x2, y2, cx, cy)
        skeleton_line.set_data([px0, px1, px2], [py0, py1, py2])

        line_q1.set_data(t[: i + 1], states[: i + 1, 0])
        line_g1.set_data(t[: i + 1], golden_traj[: i + 1, 0])
        line_err.set_data(t[: i + 1], err[: i + 1])
        return im_artist, skeleton_line, line_q1, line_g1, line_err

    anim = animation.FuncAnimation(fig, _update, frames=m, interval=int(dt * 1000), blit=True)
    plt.tight_layout()

    if save_path:
        anim.save(save_path, writer="pillow", fps=int(round(1.0 / dt)))
        print(f"[animation] Saved animation to '{save_path}'")
    else:
        plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Real-time Robot Dynamics v2 animation.")
    parser.add_argument("--frames", default="test_data/frames")
    parser.add_argument("--golden", default="test_data/golden")
    parser.add_argument("--dt", type=float, default=0.01)
    parser.add_argument("--variant", default=None, choices=["buggy", "fixed"])
    parser.add_argument("--save", default=None, help="Optional output .gif path")
    args = parser.parse_args()
    animate_replay(
        frame_dir=args.frames,
        golden_dir=args.golden,
        dt=args.dt,
        variant=args.variant,
        save_path=args.save,
    )
