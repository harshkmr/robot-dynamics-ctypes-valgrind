"""
ctypes_wrapper.py — Python bridge to the C dynamics shared library.

The library exposes three symbols:

    integrate_trajectory(state_out, torque_out, q_init, dq_init,
                         torques_in, dt, n_steps, params)  → int

    forward_kinematics(q1, q2, l1, l2, x_out, y_out)

    apply_impact(q, dq, params)

The active library is selected by the ROBOTDYN_LIB environment variable.
If unset, it defaults to the buggy version (``libdynamics_buggy``) so
that the diagnosis workflow works out of the box.

To switch to the fixed library::

    import os
    os.environ['ROBOTDYN_LIB'] = 'fixed'
    # or set it before importing this module
"""

from __future__ import annotations

import ctypes
import os
import platform
from typing import Any, Dict

import numpy as np

# ---------------------------------------------------------------------------
# Default arm parameters (matches the reference report configuration)
# ---------------------------------------------------------------------------
DEFAULT_PARAMS: Dict[str, float] = {
    "m1":      1.0,    # link 1 mass (kg)
    "m2":      1.0,    # link 2 mass (kg)
    "l1":      1.0,    # link 1 length (m)
    "l2":      0.8,    # link 2 length (m)
    "lc1":     0.5,    # link 1 COM distance (m)
    "lc2":     0.4,    # link 2 COM distance (m)
    "I1":      0.083,  # link 1 inertia (kg·m²)
    "I2":      0.053,  # link 2 inertia (kg·m²)
    "g":       9.81,   # gravity (m/s²)
    "e_rest":  0.7,    # coefficient of restitution
    "ground_y": -0.9,  # ground plane y-coordinate (m)
}


# ---------------------------------------------------------------------------
# ctypes struct mirroring ArmParams in dynamics.h
# ---------------------------------------------------------------------------
class ArmParams(ctypes.Structure):
    """Mirror of the C ``ArmParams`` struct."""

    _fields_ = [
        ("m1",      ctypes.c_double),
        ("m2",      ctypes.c_double),
        ("l1",      ctypes.c_double),
        ("l2",      ctypes.c_double),
        ("lc1",     ctypes.c_double),
        ("lc2",     ctypes.c_double),
        ("I1",      ctypes.c_double),
        ("I2",      ctypes.c_double),
        ("g",       ctypes.c_double),
        ("e_rest",   ctypes.c_double),
        ("ground_y", ctypes.c_double),
    ]

    @classmethod
    def from_dict(cls, d: Dict[str, float]) -> "ArmParams":
        """Construct from a plain Python dict."""
        return cls(**{k: v for k, v in d.items()})


# ---------------------------------------------------------------------------
# Library loader
# ---------------------------------------------------------------------------
_lib_cache: ctypes.CDLL | None = None


def _resolve_lib_path(variant: str) -> str:
    """Search for the shared library next to src/ and in build/."""
    # Root of the project (two levels up from this file's directory)
    pkg_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(pkg_dir)
    
    # Since we might build in WSL (.so) but run Python on Windows, check both
    candidates = []
    for ext in [".so", ".dll"]:
        filename = f"libdynamics_{variant}{ext}"
        candidates.extend([
            os.path.join(pkg_dir, filename),
            os.path.join(project_root, "build", filename),
            os.path.join(project_root, filename),
        ])
        
    for p in candidates:
        if os.path.exists(p):
            return p
            
    raise FileNotFoundError(
        f"C dynamics library not found.  Build it first:\n"
        f"  make\n"
        f"Searched: {candidates}"
    )


def load_library(variant: str | None = None) -> ctypes.CDLL:
    """Load (and cache) the dynamics shared library.

    Parameters
    ----------
    variant:
        ``'buggy'`` or ``'fixed'``.  Falls back to the
        ``ROBOTDYN_LIB`` environment variable, then defaults to
        ``'buggy'``.
    """
    global _lib_cache
    if variant is None:
        variant = os.environ.get("ROBOTDYN_LIB", "buggy")

    lib_path = _resolve_lib_path(variant)
    lib = ctypes.CDLL(lib_path)

    c_dbl_p = ctypes.POINTER(ctypes.c_double)

    # integrate_trajectory
    lib.integrate_trajectory.restype  = ctypes.c_int
    lib.integrate_trajectory.argtypes = [
        c_dbl_p,                         # state_out
        c_dbl_p,                         # torque_out
        c_dbl_p,                         # q_init
        c_dbl_p,                         # dq_init
        c_dbl_p,                         # torques_in
        ctypes.c_double,                 # dt
        ctypes.c_int,                    # n_steps
        ctypes.POINTER(ArmParams),       # params
    ]

    # forward_kinematics
    lib.forward_kinematics.restype  = ctypes.c_int
    lib.forward_kinematics.argtypes = [
        ctypes.c_double, ctypes.c_double,  # q1, q2
        ctypes.c_double, ctypes.c_double,  # l1, l2
        c_dbl_p, c_dbl_p,                  # x_out, y_out
    ]

    # apply_impact
    lib.apply_impact.restype  = ctypes.c_int
    lib.apply_impact.argtypes = [
        c_dbl_p,                   # q  (in/out)
        c_dbl_p,                   # dq (in/out)
        ctypes.POINTER(ArmParams), # params
    ]

    _lib_cache = lib
    return lib


def get_lib(variant: str | None = None) -> ctypes.CDLL:
    """Return the cached library, loading it on first call."""
    global _lib_cache
    if _lib_cache is None:
        return load_library(variant)
    return _lib_cache


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def run_integration(
    q_init: np.ndarray,
    dq_init: np.ndarray,
    torques_in: np.ndarray,
    dt: float,
    params_dict: Dict[str, float] | None = None,
    variant: str | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Run the C RK4 integrator and return state and torque arrays.

    Parameters
    ----------
    q_init : (2,) array
        Initial joint angles [q1, q2] in radians.
    dq_init : (2,) array
        Initial joint velocities [dq1, dq2] in rad/s.
    torques_in : (N, 2) array
        Applied torques per integration step.
    dt : float
        Time step in seconds.
    params_dict : dict, optional
        Arm physical parameters.  Defaults to ``DEFAULT_PARAMS``.
    variant : str, optional
        ``'buggy'`` or ``'fixed'``.  Overrides the ROBOTDYN_LIB env var.

    Returns
    -------
    states : ndarray, shape (N+1, 4)
        State at each time step: [q1, q2, dq1, dq2].
    torques : ndarray, shape (N+1, 2)
        Applied torques at each step: [tau1, tau2].
    """
    if params_dict is None:
        params_dict = DEFAULT_PARAMS

    lib = load_library(variant)
    params = ArmParams.from_dict(params_dict)

    torques_in = np.ascontiguousarray(torques_in, dtype=np.float64)
    n_steps    = torques_in.shape[0]

    state_out  = np.zeros((n_steps + 1) * 4, dtype=np.float64)
    torque_out = np.zeros((n_steps + 1) * 2, dtype=np.float64)
    q  = np.ascontiguousarray(q_init,  dtype=np.float64)
    dq = np.ascontiguousarray(dq_init, dtype=np.float64)
    tau_flat = torques_in.flatten()

    c_dbl_p = ctypes.POINTER(ctypes.c_double)

    ret = lib.integrate_trajectory(
        state_out.ctypes.data_as(c_dbl_p),
        torque_out.ctypes.data_as(c_dbl_p),
        q.ctypes.data_as(c_dbl_p),
        dq.ctypes.data_as(c_dbl_p),
        tau_flat.ctypes.data_as(c_dbl_p),
        ctypes.c_double(dt),
        ctypes.c_int(n_steps),
        ctypes.byref(params),
    )
    if ret != 0:
        raise RuntimeError("C integrator returned non-zero exit code")

    return (
        state_out.reshape(n_steps + 1, 4),
        torque_out.reshape(n_steps + 1, 2),
    )


def forward_kinematics(
    q1: float, q2: float,
    l1: float | None = None,
    l2: float | None = None,
) -> tuple[float, float]:
    """Compute end-effector (x, y) via the C forward-kinematics function."""
    if l1 is None:
        l1 = DEFAULT_PARAMS["l1"]
    if l2 is None:
        l2 = DEFAULT_PARAMS["l2"]

    lib = get_lib()
    x_c = ctypes.c_double(0.0)
    y_c = ctypes.c_double(0.0)
    lib.forward_kinematics(
        ctypes.c_double(q1), ctypes.c_double(q2),
        ctypes.c_double(l1), ctypes.c_double(l2),
        ctypes.byref(x_c), ctypes.byref(y_c),
    )
    return x_c.value, y_c.value


def apply_impact_wrapper(
    q: np.ndarray,
    dq: np.ndarray,
    params_dict: Dict[str, float] | None = None,
) -> None:
    """Apply the impact model to velocities in-place via the C library."""
    if params_dict is None:
        params_dict = DEFAULT_PARAMS

    lib = get_lib()
    params = ArmParams.from_dict(params_dict)
    
    q_c = np.ascontiguousarray(q, dtype=np.float64)
    dq_c = np.ascontiguousarray(dq, dtype=np.float64)
    
    ptr_q = q_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
    ptr_dq = dq_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
    
    lib.apply_impact(ptr_q, ptr_dq, ctypes.byref(params))
    
    # Copy back modified velocities
    dq[:] = dq_c[:]
