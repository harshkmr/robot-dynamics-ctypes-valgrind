"""
generate_golden.py — Generate golden reference trajectory files using
the FIXED dynamics library.

This script:
    1. Loads the compiled fixed shared library (libdynamics_fixed)
    2. Runs the RK4 integrator from a known initial condition
    3. Saves state trajectory → golden_trajectory.csv
    4. Saves torque trajectory → golden_torques.csv

These files are the ground-truth that the buggy integrator must match
after the off-by-one fix is applied.

Usage::

    # Build fixed library first:
    make
    python scripts/generate_golden.py --out test_data/golden
"""

from __future__ import annotations

import argparse
import math
import os

import numpy as np

# Force use of fixed library for golden generation
os.environ["ROBOTDYN_LIB"] = "fixed"

import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robotdyn.ctypes_wrapper import run_integration, DEFAULT_PARAMS


def generate_golden(
    out_dir: str = "test_data/golden",
    n_steps: int = 79,
    dt: float = 0.01,
) -> None:
    """Generate golden reference files.

    Parameters
    ----------
    out_dir :
        Directory to write the CSV files.
    n_steps :
        Number of integration steps (should match frame count − 1).
    dt :
        Time step (seconds).
    """
    os.makedirs(out_dir, exist_ok=True)

    # Initial conditions matching the rendered trajectory
    q_init  = np.array([math.pi / 2,  math.pi / 6])
    dq_init = np.array([0.0, 0.0])

    # Gravity-compensation torques (constant, zero feedforward)
    torques_in = np.zeros((n_steps, 2), dtype=np.float64)

    print(f"Running FIXED integrator for {n_steps} steps (dt={dt}s) ...")
    states, torques = run_integration(
        q_init=q_init,
        dq_init=dq_init,
        torques_in=torques_in,
        dt=dt,
        params_dict=DEFAULT_PARAMS,
        variant="fixed",
    )

    # Save trajectories
    traj_path   = os.path.join(out_dir, "golden_trajectory.csv")
    torque_path = os.path.join(out_dir, "golden_torques.csv")

    np.savetxt(traj_path,   states[:, :2], delimiter=",",
               header="q1,q2",  comments="")
    np.savetxt(torque_path, torques,        delimiter=",",
               header="tau1,tau2", comments="")

    print(f"Golden trajectory saved to {traj_path}")
    print(f"Golden torques    saved to {torque_path}")
    print(f"Rows: {len(states)}  (steps + 1)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Generate golden reference files")
    parser.add_argument("--out",    default="test_data/golden")
    parser.add_argument("--steps",  type=int, default=79)
    parser.add_argument("--dt",     type=float, default=0.01)
    args = parser.parse_args()
    generate_golden(args.out, args.steps, args.dt)
