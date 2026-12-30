# 03 — Angle Extraction from PNG Frames

## The Problem

The C integrator needs initial joint angles (q1, q2) and velocities.
We extract these from PNG frames of the simulated arm.

## Marker Strategy

Each joint has a distinct coloured circular marker:

| Marker | Colour | Role |
|---|---|---|
| Base | RED (220, 40, 40) | Shoulder pivot (fixed) |
| Elbow | GREEN (50, 200, 60) | Elbow pivot |
| End-effector | BLUE (50, 80, 220) | Arm tip |

## Coordinate Transform

Images have (0,0) at top-left with **+y downward**.
Physics has +y **upward**. We invert the y-delta:

```
Δx₁ = elbow_x - base_x
Δy₁ = -(elbow_y - base_y)   ← flip!
q1  = atan2(Δy₁, Δx₁)

abs_angle_2 = atan2(-(tip_y - elbow_y), tip_x - elbow_x)
q2 = abs_angle_2 - q1
```

## Phase Unwrapping

`atan2` returns values in `[-π, +π]`. Across frames, joint angles can
cross this boundary, causing artificial jumps of `2π`. `np.unwrap()`
removes these jumps.

## Velocity Estimation

Finite differences on noisy angle data amplify noise. Instead, we use
a **Savitzky-Golay filter** with `deriv=1` to simultaneously smooth
and differentiate.
