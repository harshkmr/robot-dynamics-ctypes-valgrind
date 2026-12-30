# 05 — Fix and Verify: Solution

## Expected Test Output

```
$ ROBOTDYN_LIB=fixed pytest tests/ -v --tb=short

tests/test_frame_loader.py::test_load_frames_count          PASSED
tests/test_frame_loader.py::test_load_frames_shape          PASSED
tests/test_frame_loader.py::test_load_frames_sorted         PASSED
tests/test_frame_loader.py::test_load_frames_missing_dir    PASSED
tests/test_frame_loader.py::test_load_frames_empty_dir      PASSED
tests/test_frame_loader.py::test_frame_count                PASSED
tests/test_angle_extractor.py::test_angle_extraction_accuracy[...] PASSED (x4)
tests/test_angle_extractor.py::test_estimate_velocities_linear    PASSED
tests/test_dynamics.py::test_initial_state_stored           PASSED
tests/test_dynamics.py::test_output_shape                   PASSED
tests/test_dynamics.py::test_forward_kinematics_import      PASSED
tests/test_dynamics.py::test_energy_decreases_under_damping PASSED
tests/test_dynamics.py::test_trajectory_matches_golden      PASSED
tests/test_dynamics.py::test_impact_divergence_detection[buggy] PASSED
tests/test_dynamics.py::test_impact_divergence_detection[fixed] PASSED

15 passed in X.Xs
```

## Plot Description

**Buggy**: After t ≈ 0.55 s (impact), joint angles explode to ±100°+
and torques oscillate with amplitude >50 N·m. End-effector path leaves
the workspace entirely.

**Fixed**: Trajectory smoothly continues post-impact with decaying
bounce, torques stay bounded at ≤20 N·m. End-effector traces a small
arc above the ground plane. Matches golden reference within 10⁻³ rad.

## Prevention Practices

1. **Use `< N` consistently** — never use `<= N-1` for array bounds
2. **AddressSanitizer in CI** (`-fsanitize=address`) catches this at build time
3. **Static analysis** (`cppcheck`, `clang-tidy`) flags `<= SIZE` patterns
4. **Code review** — a second reader would spot `<= STATE_DIM` immediately
5. **Unit tests at the C level** that allocate exact-size buffers and
   run under Valgrind as part of CI
