# 01 — Setup: Problem

## Task

Confirm the project builds and the test data pipeline runs end-to-end.

## Steps

1. Open a WSL terminal and navigate to the project root.
2. Run `make` — verify both libraries compile without warnings.
3. Run `python3 scripts/generate_test_frames.py` — verify 80 PNG frames appear in `test_data/frames/`.
4. Run `python3 scripts/generate_golden.py` — verify two CSV files appear in `test_data/golden/`.
5. Run `python3 -m robotdyn.replay` — observe the FAIL output (bug is active).

## Expected Output of Step 5

```
[replay] Max torque error     : X.XXXXXX N·m  (FAIL)
[replay] Max trajectory error : X.XXXXXX rad  (FAIL)
[replay] Overall              : FAIL ❌ — bug present, run Valgrind to diagnose
```

## Questions to Consider

1. Why does the replay fail even though the C code compiles without errors?
2. What does the `ROBOTDYN_LIB` environment variable control?
3. How many RK4 sub-steps does the integrator take per time step?
