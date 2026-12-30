# 04 — Bug Diagnosis: Solution

## Valgrind Findings

- **Source**: `compute_derivatives()` in `dynamics.c`, the loop at the end
- **Write size**: 8 bytes (one `double`)
- **Address**: 0 bytes **after** the 32-byte `deriv[]` buffer (`4 * sizeof(double) = 32`)
- **Count**: 316 occurrences (4 evaluations/step × 79 steps)

## GDB Watchpoint Findings

- Watchpoint fires with `i == 4` (one past the valid range 0–3)
- Call stack: `compute_derivatives` ← `rk4_step` ← `integrate_trajectory`

## The Fix

```diff
- for (int i = 0; i <= STATE_DIM; i++)
+ for (int i = 0; i <  STATE_DIM; i++)
```

A single character change: `<=` → `<`.

After `bash scripts/apply_fix.sh`, all 12 pytest tests pass and the
trajectory matches the golden reference within 10⁻³ rad.
