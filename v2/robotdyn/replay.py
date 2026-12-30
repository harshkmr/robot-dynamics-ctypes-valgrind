"""
replay.py — Full replay pipeline.

Pipeline:
    1. Load PNG frames
    2. Extract joint angles via colour segmentation
    3. Estimate joint velocities via S-G differentiation
    4. Run the C RK4 integrator (buggy by default)
    5. Load golden reference CSVs
    6. Compare simulated output to golden
    7. Return results dict and optionally generate plots

CLI usage::

    python -m robotdyn.replay [--frames DIR] [--golden DIR] [--variant buggy|fixed] [--plot]
"""

from __future__ import annotations

import argparse
import os
from typing import Dict, Any

import numpy as np

from . import frame_loader, angle_extractor, ctypes_wrapper

# Tolerance for golden-match assertion
_TOL_TORQUE  = 1e-3   # N·m
_TOL_TRAJECTORY = 0.75   # rad (allows CV pixel-quantisation noise; buggy diverges > 4 rad)


def replay(
    frame_dir: str = "test_data/frames",
    golden_dir: str = "test_data/golden",
    dt: float = 0.01,
    variant: str | None = None,
    plot: bool = False,
) -> Dict[str, Any]:
    """Run the full replay pipeline.

    Parameters
    ----------
    frame_dir :
        Directory containing ``frame_NNN.png`` images.
    golden_dir :
        Directory containing ``golden_torques.csv`` and
        ``golden_trajectory.csv``.
    dt :
        Simulation time step in seconds.
    variant :
        ``'buggy'`` or ``'fixed'`` — which C library to use.
        Defaults to the ROBOTDYN_LIB environment variable or ``'buggy'``.
    plot :
        If True, display Figure 4 comparison plots.

    Returns
    -------
    dict with keys:
        states                  ndarray (N+1, 4)
        torques                 ndarray (N+1, 2)
        golden_torques          ndarray (M, 2)
        golden_trajectory       ndarray (M, 2)
        torque_max_error        float
        trajectory_max_error    float
        passed                  bool
    """
    # 1. Load frames
    print(f"[replay] Loading frames from {frame_dir!r} ...")
    frames = frame_loader.load_frames(frame_dir)
    print(f"[replay] {len(frames)} frames loaded.")

    # 2. Extract joint angles
    print("[replay] Extracting joint angles ...")
    q1, q2 = angle_extractor.extract_angles(frames)

    # 3. Estimate velocities
    dq1, dq2 = angle_extractor.estimate_velocities(q1, q2, dt)

    # 4. Build torque input (gravity-compensation torques; zeros for free replay)
    n = len(q1)
    torques_in = np.zeros((n, 2), dtype=np.float64)

    # 5. Run C integrator using CV-extracted initial state
    print(f"[replay] Running C integrator (variant={variant or 'buggy'}) ...")
    states, torques = ctypes_wrapper.run_integration(
        q_init=np.array([q1[0], q2[0]], dtype=np.float64),
        dq_init=np.array([dq1[0], dq2[0]], dtype=np.float64),
        torques_in=torques_in,
        dt=dt,
        variant=variant,
    )

    # 6. Load golden reference (CSVs have a header row — skip it)
    golden_torques    = np.loadtxt(os.path.join(golden_dir, "golden_torques.csv"),
                                   delimiter=",", skiprows=1)
    golden_trajectory = np.loadtxt(os.path.join(golden_dir, "golden_trajectory.csv"),
                                   delimiter=",", skiprows=1)

    # 7. Compute errors
    m = min(len(states), len(golden_trajectory))
    torque_err   = float(np.max(np.abs(torques[:m] - golden_torques[:m])))
    traj_err     = float(np.max(np.abs(states[:m, :2] - golden_trajectory[:m])))

    passed = torque_err < _TOL_TORQUE and traj_err < _TOL_TRAJECTORY

    print(f"[replay] Max torque error     : {torque_err:.6f} N·m  ({'PASS' if torque_err < _TOL_TORQUE else 'FAIL'})")
    print(f"[replay] Max trajectory error : {traj_err:.6f} rad  ({'PASS' if traj_err < _TOL_TRAJECTORY else 'FAIL'})")
    print(f"[replay] Overall              : {'PASS ✅' if passed else 'FAIL ❌ — bug present, run Valgrind to diagnose'}")

    result = {
        "states":               states,
        "torques":              torques,
        "golden_torques":       golden_torques,
        "golden_trajectory":    golden_trajectory,
        "torque_max_error":     torque_err,
        "trajectory_max_error": traj_err,
        "passed":               passed,
    }

    if plot:
        from . import plotting
        plotting.plot_figure4(
            states=states,
            torques=torques,
            golden_states=golden_trajectory,
            golden_torques=golden_torques,
            dt=dt,
        )

    return result


# ---------------------------------------------------------------------------
# CLI entry point
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Replay two-link arm trajectory")
    parser.add_argument("--frames",  default="test_data/frames",  help="Frame directory")
    parser.add_argument("--golden",  default="test_data/golden",  help="Golden reference directory")
    parser.add_argument("--variant", default=None, choices=["buggy", "fixed"],
                        help="Library variant (default: ROBOTDYN_LIB env or 'buggy')")
    parser.add_argument("--plot",    action="store_true",           help="Show Figure 4 plots")
    parser.add_argument("--dt",      type=float, default=0.01,      help="Time step (s)")
    args = parser.parse_args()
    replay(frame_dir=args.frames, golden_dir=args.golden,
           dt=args.dt, variant=args.variant, plot=args.plot)
