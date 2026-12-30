# Repair Python ctypes Robot Dynamics Replay with Valgrind

A Python + C project that simulates a **two-link planar robot arm**,
reproduces the torque and end-effector trajectory traces from the
reference robotics report (Figure 4), and demonstrates how to diagnose
an off-by-one memory bug using Valgrind and GDB.

## Project Layout

```
src/              C dynamics library source
  dynamics.h      Public API and struct definitions
  dynamics.c      RK4 integrator — BUGGY version (off-by-one write)
  dynamics_fixed.c  Corrected integrator
robotdyn/         Python package
  frame_loader.py   Load PNG frame sequences
  angle_extractor.py  Extract joint angles from frames
  ctypes_wrapper.py   ctypes bridge to C library
  replay.py         Full pipeline: load → extract → integrate → compare
  plotting.py       Matplotlib visualisation (Figure 4 reproduction)
scripts/          Utility scripts
  generate_test_frames.py  Render synthetic arm PNG frames
  generate_golden.py       Generate golden reference CSV files
  run_valgrind.sh          Valgrind diagnostic wrapper
  run_gdb.sh               GDB watchpoint diagnostic wrapper
exercises/        Structured learning exercises
  01-setup/
  02-ctypes-wrapper/
  03-angle-extraction/
  04-bug-diagnosis/
  05-fix-and-verify/
tests/            Python test suite (fails on buggy, passes on fixed)
docs/             Background material and report notes
```

## Quick Start

### Prerequisites

- WSL 2 (Ubuntu) for Valgrind and GDB
- Python ≥ 3.10
- GCC (`sudo apt install gcc valgrind gdb`)
- Python deps: `pip install -r requirements.txt`

### Build

```bash
# In WSL terminal:
make            # builds both buggy and fixed shared libraries
```

### Generate Test Data

```bash
python scripts/generate_test_frames.py   # renders synthetic PNG frames
python scripts/generate_golden.py        # produces golden reference CSVs
```

### Run the Replay (will show divergence with buggy lib)

```bash
python -m robotdyn.replay
```

### Diagnose the Bug

```bash
# Valgrind (WSL):
bash scripts/run_valgrind.sh

# GDB (WSL):
bash scripts/run_gdb.sh

# AddressSanitizer:
make asan
LD_PRELOAD=build/libdynamics_asan.so python -m robotdyn.replay
```

### Apply the Fix and Verify

```bash
make use-fixed     # swaps active library to fixed version
python -m robotdyn.replay
pytest tests/ -v
```

## The Bug

In `src/dynamics.c`, `compute_derivatives()` contains:

```c
for (int i = 0; i <= STATE_DIM; i++) {  // BUG: <= should be <
    (void)deriv[i];
}
```

`STATE_DIM = 4`, so the loop runs `i = 0, 1, 2, 3, 4` — writing
to `deriv[4]`, one slot past the end of the 4-element buffer.
This corrupts the stack silently until the first impact event,
at which point the trajectory diverges from the golden reference.

See [`docs/bug_analysis.md`](docs/bug_analysis.md) for the full
Valgrind and GDB diagnostic session transcripts.


---

## v2.1 (`v2/` Directory)

`v2/` upgrades the project with:
1. **Deterministic Trajectory Divergence (`v2/src/dynamics.c`)**: Struct-wrapped RK4 stack layout so the off-by-one write deterministically zeroes `dt` and stalls the integrator (`4.25 rad` divergence).
2. **OpenCV + Kalman Filter (`v2/robotdyn/angle_extractor.py`)**: HSV contour localisation + discrete 2-state Kalman velocity estimation.
3. **Real-Time Side-by-Side Animation (`v2/robotdyn/animation.py`)**: Live/GIF playback of rendered frames with C-integrated skeleton overlay and error plots.
4. **Automatic C Build (`v2/setup.py`)**: `pip install .` compiles the C shared libraries automatically.
5. **GitHub Actions CI (`v2/.github/workflows/ci.yml`)**: Automated `make test-c`, `make valgrind`, and `pytest` checks.

### Quick Start (`v2.1`)
```bash
cd v2
make
python3 -m robotdyn.replay                  # Buggy: FAIL (4.25 rad error)
make valgrind                               # Catches off-by-one memory bug
ROBOTDYN_LIB=fixed python3 -m robotdyn.replay   # Fixed: PASS
ROBOTDYN_LIB=fixed pytest tests/ -v             # 20 passed
ROBOTDYN_LIB=fixed python3 -m robotdyn.animation --save replay_fixed.gif
```
