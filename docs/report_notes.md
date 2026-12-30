# Reference Report Notes — Figure 4

## What Figure 4 Should Show

Figure 4 of the reference robotics report presents a **4-panel composite
plot** of the two-link arm trajectory with one impact event:

| Panel | X-axis | Y-axis | Description |
|---|---|---|---|
| Top-left | Time (s) | τ1 (N·m) | Shoulder joint torque |
| Top-right | Time (s) | τ2 (N·m) | Elbow joint torque |
| Bottom-left | Time (s) | q1, q2 (°) | Joint angle traces |
| Bottom-right | x (m) | y (m) | End-effector XY path |

### Characteristic features

1. **Before impact** (0 – 0.55 s):
   - q1 sweeps from +90° to -30° (smooth quintic profile)
   - q2 sweeps from +30° to -60° simultaneously
   - Torques are gravity-dominated; τ1 ≈ 8–12 N·m, τ2 ≈ 3–6 N·m
   - End-effector traces a curved arc downward

2. **Impact event** (t ≈ 0.55 s):
   - Vertical dashed line marks the collision with ground y = −0.9 m
   - Torques show a brief spike (impulsive force)
   - Joint velocities are reversed according to e = 0.7 (restitution)

3. **Post-impact** (0.55 – 0.80 s):
   - Arm bounces with decaying oscillation
   - Torques oscillate around gravity-equilibrium values
   - End-effector traces a smaller arc above the ground

### What the Bug Causes

With the buggy integrator, the trajectory **matches Figure 4 up to the
impact**, then diverges:

- Joint angles explode (|q| > 5 rad after 2–3 steps post-impact)
- Torques show large-amplitude oscillations (≥10× expected magnitude)
- End-effector path leaves the valid workspace entirely

This divergence is precisely what Valgrind identifies as originating
from the `compute_derivatives()` off-by-one write.

## Reproduction

```bash
# Run with buggy library (shows divergence)
python -m robotdyn.replay --variant buggy --plot

# Run with fixed library (matches Figure 4)
python -m robotdyn.replay --variant fixed --plot
```

Save both plots as `figure4_buggy.png` and `figure4_fixed.png` for
side-by-side comparison.
