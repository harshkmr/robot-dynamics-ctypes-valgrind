# 05 — Fix and Verify

## Verification Strategy

A fix is only complete when:

1. **Valgrind reports zero errors** on the fixed library
2. **Automated tests pass** (`pytest tests/ -v`)
3. **Golden reference matches** (trajectory error < 10⁻³ rad)
4. **Figure 4 reproduction** visually matches the reference

## Test Hierarchy

| Level | Test | What it checks |
|---|---|---|
| C | `test_harness.c` | FK sanity, null guards, impact reflection |
| Python | `test_frame_loader.py` | Frame loading correctness |
| Python | `test_angle_extractor.py` | Angle extraction accuracy |
| Python | `test_dynamics.py` | Integrator shapes, golden match |

## The Golden Match Test

The key test `test_trajectory_matches_golden` is **skipped** when
`ROBOTDYN_LIB=buggy` and **runs** when `ROBOTDYN_LIB=fixed`.

This intentional skip design means:
- CI always passes (doesn't block on the known bug)
- Once fixed, the golden-match test acts as a regression guard

## Running the Full Verification

```bash
# Buggy (expect some failures)
pytest tests/ -v

# Fixed (all should pass)
ROBOTDYN_LIB=fixed pytest tests/ -v

# Generate plots for visual comparison
python -m robotdyn.replay --variant buggy --plot  # shows divergence
python -m robotdyn.replay --variant fixed --plot  # matches Figure 4
```
