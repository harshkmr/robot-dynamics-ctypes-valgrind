"""
plotting.py — Reproduce Figure 4 of the reference robotics report.

Figure 4 layout (2×2 subplots):
    [0,0]  Shoulder torque τ1 vs time  (simulated vs golden)
    [0,1]  Elbow torque τ2 vs time     (simulated vs golden)
    [1,0]  Joint angles q1, q2 vs time
    [1,1]  End-effector XY path        (simulated vs golden)

Impact events are marked with vertical dashed lines.
"""

from __future__ import annotations

import os
from typing import Optional

import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np

from .ctypes_wrapper import DEFAULT_PARAMS, forward_kinematics


def _compute_ee_path(states: np.ndarray, l1: float, l2: float) -> np.ndarray:
    """Compute end-effector (x, y) from state sequence."""
    ee = np.zeros((len(states), 2))
    for i, s in enumerate(states):
        ee[i, 0], ee[i, 1] = forward_kinematics(s[0], s[1], l1, l2)
    return ee


def _detect_impacts(states: np.ndarray, ground_y: float, l1: float, l2: float) -> list[int]:
    """Return indices where the end-effector crosses the ground plane."""
    ee = _compute_ee_path(states, l1, l2)
    below = ee[:, 1] <= ground_y
    # Rising edge: frame where crossing from above to below
    return [i for i in range(1, len(below)) if below[i] and not below[i - 1]]


def plot_figure4(
    states: np.ndarray,
    torques: np.ndarray,
    golden_states: Optional[np.ndarray] = None,
    golden_torques: Optional[np.ndarray] = None,
    dt: float = 0.01,
    params: dict | None = None,
    save_path: Optional[str] = None,
    show: bool = True,
) -> plt.Figure:
    """Generate Figure 4 — torque and end-effector trajectory plots.

    Parameters
    ----------
    states : (N, 4) array
        Simulated state sequence.
    torques : (N, 2) array
        Simulated torque sequence.
    golden_states : (M, 2) array, optional
        Reference joint-angle sequence.
    golden_torques : (M, 2) array, optional
        Reference torque sequence.
    dt : float
        Time step for x-axis (seconds).
    params : dict, optional
        Arm parameters (for FK).  Defaults to DEFAULT_PARAMS.
    save_path : str, optional
        If given, save the figure to this path.
    show : bool
        If True, call plt.show().

    Returns
    -------
    matplotlib.figure.Figure
    """
    if params is None:
        params = DEFAULT_PARAMS

    l1, l2   = params["l1"], params["l2"]
    ground_y = params["ground_y"]

    t  = np.arange(len(states))   * dt
    tg = np.arange(len(golden_states)) * dt if golden_states is not None else None

    # End-effector paths
    ee_sim    = _compute_ee_path(states, l1, l2)
    if golden_states is not None:
        # golden_states may be (M,2) [q1,q2] or (M,4) [q1,q2,dq1,dq2]
        if golden_states.ndim == 1 or golden_states.shape[1] == 2:
            gs4 = np.column_stack([golden_states, np.zeros((len(golden_states), 2))])
        else:
            gs4 = golden_states
        ee_golden = _compute_ee_path(gs4, l1, l2)
    else:
        ee_golden = None

    # Impact events
    impacts = _detect_impacts(states, ground_y, l1, l2)

    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.suptitle(
        "Two-Link Arm Dynamics — Figure 4 Reproduction\n"
        "(dashed red = golden reference, solid blue = simulated)",
        fontsize=12,
    )

    # ---- [0,0] Shoulder torque ----
    ax = axes[0, 0]
    ax.plot(t, torques[:, 0], "b-",  linewidth=1.5, label="Simulated $\\tau_1$")
    if golden_torques is not None and tg is not None:
        ax.plot(tg, golden_torques[:, 0], "r--", linewidth=1.5, label="Golden $\\tau_1$")
    for idx in impacts:
        ax.axvline(idx * dt, color="orange", linestyle=":", linewidth=1, alpha=0.8)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$\\tau_1$ (N·m)")
    ax.set_title("Shoulder Torque")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # ---- [0,1] Elbow torque ----
    ax = axes[0, 1]
    ax.plot(t, torques[:, 1], "b-",  linewidth=1.5, label="Simulated $\\tau_2$")
    if golden_torques is not None and tg is not None:
        ax.plot(tg, golden_torques[:, 1], "r--", linewidth=1.5, label="Golden $\\tau_2$")
    for idx in impacts:
        ax.axvline(idx * dt, color="orange", linestyle=":", linewidth=1, alpha=0.8)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$\\tau_2$ (N·m)")
    ax.set_title("Elbow Torque")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # ---- [1,0] Joint angles ----
    ax = axes[1, 0]
    ax.plot(t, np.degrees(states[:, 0]), "b-",  linewidth=1.5, label="$q_1$ (shoulder)")
    ax.plot(t, np.degrees(states[:, 1]), "g-",  linewidth=1.5, label="$q_2$ (elbow)")
    if golden_states is not None and tg is not None:
        ax.plot(tg, np.degrees(golden_states[:, 0]), "r--", linewidth=1.5, alpha=0.7)
        ax.plot(tg, np.degrees(golden_states[:, 1]), "m--", linewidth=1.5, alpha=0.7)
    for idx in impacts:
        ax.axvline(idx * dt, color="orange", linestyle=":", linewidth=1, alpha=0.8,
                   label="Impact" if idx == impacts[0] else "")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle (degrees)")
    ax.set_title("Joint Angles")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # ---- [1,1] End-effector XY ----
    ax = axes[1, 1]
    ax.plot(ee_sim[:, 0], ee_sim[:, 1], "b-", linewidth=1.5, label="Simulated")
    if ee_golden is not None:
        ax.plot(ee_golden[:, 0], ee_golden[:, 1], "r--", linewidth=1.5, label="Golden")
    ax.axhline(ground_y, color="brown", linestyle="-", linewidth=2, label=f"Ground (y={ground_y}m)")
    # Mark start and end
    ax.scatter(ee_sim[0, 0],  ee_sim[0, 1],  c="green",  s=60, zorder=5, label="Start")
    ax.scatter(ee_sim[-1, 0], ee_sim[-1, 1], c="red",    s=60, zorder=5, label="End")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("End-Effector Path")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_aspect("equal")

    plt.tight_layout()

    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches="tight")
        print(f"[plotting] Figure saved to {save_path}")

    if show:
        plt.show()

    return fig
