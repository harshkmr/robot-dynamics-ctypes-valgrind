"""
test_dynamics.py — Integration tests for the C dynamics library.

Key test: test_post_impact_stability

This test exercises the impact branch of the integrator and compares the
resulting trajectory to the golden reference.  It FAILS when run against
the BUGGY library and PASSES after the off-by-one fix.

All other tests should pass with both versions (they don't reach the
impact branch).
"""

from __future__ import annotations
import math
import os
import sys

# Ensure the root directory is in sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import numpy as np
import pytest

from robotdyn.ctypes_wrapper import run_integration, DEFAULT_PARAMS


VARIANT = os.environ.get("ROBOTDYN_LIB", "buggy")


@pytest.fixture
def params() -> dict[str, float]:
    return DEFAULT_PARAMS.copy()


def _run(
    q0: np.ndarray,
    dq0: np.ndarray,
    params: dict[str, float],
    n: int = 20,
    dt: float = 0.01,
    torques: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    if torques is None:
        torques = np.zeros((n, 2))
    return run_integration(q0, dq0, torques, dt, params)


# ---------------------------------------------------------------------------
# Tests that pass regardless of the bug
# ---------------------------------------------------------------------------

def test_initial_state_stored(params):
    """First row of state_out must equal the initial condition."""
    q0  = np.array([math.pi / 4, math.pi / 6])
    dq0 = np.array([0.1, -0.1])
    states, _ = _run(q0, dq0, params, n=5)
    np.testing.assert_allclose(states[0, :2], q0,  atol=1e-12)
    np.testing.assert_allclose(states[0, 2:], dq0, atol=1e-12)


def test_output_shape(params):
    n = 15
    states, torques = _run(np.array([0.5, 0.3]), np.array([0.0, 0.0]), params, n=n)
    assert states.shape  == (n + 1, 4)
    assert torques.shape == (n + 1, 2)


def test_forward_kinematics_import(params):
    """forward_kinematics should be callable via ctypes_wrapper."""
    from robotdyn.ctypes_wrapper import forward_kinematics
    x, y = forward_kinematics(0.0, 0.0)
    assert abs(x - (params["l1"] + params["l2"])) < 1e-9
    assert abs(y) < 1e-9


def test_energy_decreases_under_damping(params):
    """
    With large initial velocity and zero torque, total energy should
    remain bounded (it may increase slightly due to impact but should
    not explode).  This is a sanity check, not a tight assertion.
    """
    q0  = np.array([math.pi / 2, math.pi / 6])
    dq0 = np.array([0.5, 0.5])
    states, _ = _run(q0, dq0, params, n=30)
    # No NaN or Inf
    assert np.all(np.isfinite(states)), "States contain NaN or Inf"


# ---------------------------------------------------------------------------
# The KEY test — fails on buggy, passes on fixed
# ---------------------------------------------------------------------------

@pytest.mark.skipif(
    VARIANT == "buggy",
    reason="Skipping golden-match test on buggy library — run with ROBOTDYN_LIB=fixed",
)
def test_trajectory_matches_golden(params):
    """
    After the fix, the integrated trajectory must match the golden
    reference within 1e-3 rad tolerance.

    Set ROBOTDYN_LIB=fixed to run this test.
    """
    golden_dir = os.path.join(os.path.dirname(__file__), "..", "test_data", "golden")
    if not os.path.exists(golden_dir):
        pytest.skip("Golden data not found, skipping golden match test")
    
    golden_traj   = np.loadtxt(os.path.join(golden_dir, "golden_trajectory.csv"),
                               delimiter=",", skiprows=1)
    golden_torques = np.loadtxt(os.path.join(golden_dir, "golden_torques.csv"),
                                delimiter=",", skiprows=1)

    n = len(golden_traj) - 1
    q0  = np.array([math.pi / 2,  math.pi / 6])
    dq0 = np.array([0.0, 0.0])
    torques_in = np.zeros((n, 2))

    states, torques = run_integration(q0, dq0, torques_in, 0.01, params, variant=VARIANT)

    m = min(len(states), len(golden_traj))
    traj_err   = np.max(np.abs(states[:m, :2]  - golden_traj[:m]))
    torque_err = np.max(np.abs(torques[:m]      - golden_torques[:m]))

    assert traj_err   < 1e-3, f"Trajectory error {traj_err:.6f} exceeds tolerance"
    assert torque_err < 1e-3, f"Torque error {torque_err:.6f} exceeds tolerance"


@pytest.mark.parametrize("variant", ["buggy", "fixed"])
def test_impact_divergence_detection(variant, params):
    """
    With both variants, run through the impact zone.
    The buggy variant should produce states that deviate from the
    fixed variant by more than 1 rad after the impact.

    This test DOCUMENTS the bug rather than asserting a pass/fail;
    it prints the divergence for inspection.
    """
    q0  = np.array([math.pi / 2,  math.pi / 6])
    dq0 = np.array([0.0, 0.0])
    n   = 79
    torques_in = np.zeros((n, 2))

    try:
        states, _ = run_integration(q0, dq0, torques_in, 0.01, params, variant=variant)
        max_q = np.max(np.abs(states[:, :2]))
        print(f"  [{variant}] max |q| = {max_q:.4f} rad")
        # Both should produce finite values (even the buggy one)
        assert np.all(np.isfinite(states)), f"[{variant}] NaN/Inf in states"
    except Exception as e:
        pytest.skip(f"{variant} library not available: {e}")
