# 01 — Project Setup and Overview

This exercise walks you through the project structure and confirms your
environment is correctly configured.

## What You Will Learn

- How the Python + C shared library architecture works
- What ctypes is and why we use it instead of writing pure Python
- How the test data pipeline works (PNG frames → angles → integrator → trajectory)

## Prerequisites

- WSL 2 (Ubuntu) with GCC, Valgrind, GDB
- Python ≥ 3.10 with numpy, Pillow, scipy, matplotlib
- `make` available in WSL

## Environment Check

```bash
# In WSL:
gcc --version        # should show GCC 11+
valgrind --version   # should show 3.18+
gdb --version        # should show 12+
python3 --version    # should show 3.10+

# Build the C libraries:
make
# Expected output:
#   Built buggy library: build/libdynamics_buggy.so
#   Built fixed library: build/libdynamics_fixed.so
#   Active library (BUGGY): build/libdynamics.so
```

## Project Architecture

```
PNG frames  →  frame_loader  →  angle_extractor  →  ctypes_wrapper  →  C integrator
                                                                           ↓
                                          golden CSV  ←  replay.py  ←  state arrays
```

## Key Files

| File | Purpose |
|---|---|
| `src/dynamics.c` | C RK4 integrator (BUGGY) |
| `src/dynamics_fixed.c` | C RK4 integrator (FIXED) |
| `robotdyn/ctypes_wrapper.py` | Python bridge |
| `robotdyn/replay.py` | End-to-end pipeline |
| `scripts/run_valgrind.sh` | Diagnosis script |
