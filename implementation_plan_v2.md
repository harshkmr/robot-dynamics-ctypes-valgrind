# Implementation Plan: Robot Dynamics 2.0

## Goal Description
This plan covers five major improvements to the Robot Dynamics project to elevate it from a basic ctypes demonstration to a robust, professional robotics pipeline. The improvements target physics engine memory bugs, advanced computer vision tracking, real-time animation, package distribution, and continuous integration.

## Proposed Changes

---
### 1. True Mathematical Divergence via Deterministic Memory Layout (C/Physics)
**Summary**: Currently, the off-by-one bug in `compute_derivatives` clobbers an adjacent stack variable `k2[0]`, which happens to be harmless because `k2` is recalculated immediately. We will encapsulate the RK4 state inside a `struct` to force a deterministic stack layout across all compilers. 

#### [MODIFY] `src/dynamics.c`
We will wrap the step components into a struct to guarantee that the `dt` parameter sits exactly adjacent to the `deriv` arrays.
```c
// Inside rk4_step:
struct {
    double k1[STATE_DIM];
    double dt;
} mem;
mem.dt = dt_in;

// The buggy write in compute_derivatives to deriv[4] will now deterministically 
// overwrite mem.dt, zeroing it out and stalling the integrator!
```
This guarantees the Python replay script will experience catastrophic trajectory divergence (`FAIL ❌`) when running the buggy library, exactly as specified in the robotics report.

---
### 2. Advanced Computer Vision & Kalman Tracking (Python/CV)
**Summary**: The current naive RGB pixel averaging is susceptible to noise, and the Savitzky-Golay filter causes severe edge effects for initial velocity (`dq[0] = 1.19 rad/s`). We will upgrade to OpenCV and a Kalman Filter.

#### [MODIFY] `robotdyn/angle_extractor.py`
- Switch to `cv2.cvtColor(..., cv2.COLOR_RGB2HSV)` for robust color segmentation.
- Use `cv2.findContours` and `cv2.minEnclosingCircle` for sub-pixel marker localization.
- Implement a discrete **Kalman Filter** to estimate both position and velocity (`q1, q2, dq1, dq2`) recursively. This smooths out pixel quantization noise and provides an accurate `0.0 rad/s` initial velocity.
- Add `opencv-python` to standard dependencies.

---
### 3. Real-Time Animation (Visualization)
**Summary**: Static plots don't do justice to robotics. We will add a real-time playback tool.

#### [NEW] `robotdyn/animation.py`
- Uses `matplotlib.animation.FuncAnimation`.
- Left pane: The rendered PNG frames playing as video, with the C-integrated skeleton drawn on top as an overlay.
- Right pane: Live-updating strip charts for joint torques and trajectory errors.
- CLI entrypoint: `python -m robotdyn.animation`

---
### 4. Seamless Python Packaging (DevOps)
**Summary**: Currently, the user must run `make` manually. We will integrate the Makefile into Python's `setuptools` build process.

#### [MODIFY] `setup.py`
- Add a custom `build_ext` subclass that intercepts `pip install .`
- The script will automatically shell out to `make` (or `make CC=x86_64-w64-mingw32-gcc` if cross-compiling), and copy the `.so`/`.dll` files directly into the installed `robotdyn` site-packages folder.
- This maintains the `ctypes` nature of the project while providing a modern `pip install` developer experience.

---
### 5. Continuous Integration (GitHub Actions)
**Summary**: To ensure the C-code and Python wrappers never regress, we will add a CI pipeline.

#### [NEW] `.github/workflows/ci.yml`
- A standard GitHub Actions matrix workflow.
- **Jobs**:
  - `build-and-test`: Runs on `ubuntu-latest`.
  - Steps: Checkout, Setup Python, `pip install .[dev,cv]`, `make test-c`, `make valgrind` (asserts the memory bug is caught), and `pytest tests/ -v`.

## User Review Required
> [!IMPORTANT]
> - **Kalman Filter tuning**: A standard linear Kalman filter will be used for tracking the phase-unwrapped angles. Since the true system is nonlinear (double pendulum), we will use high process noise to let it track the measurements closely while smoothing the velocities. 
> - **ctypes structure**: By overriding `build_ext` in `setup.py`, the shared libraries will be placed inside the `robotdyn` Python package. We will update `ctypes_wrapper.py` to search relative to `__file__` so everything works seamlessly.

## Verification Plan
### Automated Tests
1. `make test-c` and `make valgrind` to ensure the deterministic memory layout correctly catches the bug.
2. `pytest tests/ -v` to ensure the OpenCV Kalman filter passes the angle extraction tests.
### Manual Verification
1. Run `python -m robotdyn.replay` with the buggy library to visually verify that it now fails with a huge trajectory error.
2. Run `python -m robotdyn.animation` to watch the real-time matplotlib animation.
