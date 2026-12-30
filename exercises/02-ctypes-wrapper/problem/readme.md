# 02 — ctypes Wrapper: Problem

## Task

Trace through `robotdyn/ctypes_wrapper.py` and answer the following:

1. Open `robotdyn/ctypes_wrapper.py` and find where `argtypes` is set for
   `integrate_trajectory`. Count the argument types. Does it match the
   C function signature in `src/dynamics.h`?

2. What happens if you pass a `np.float32` array instead of `np.float64`?
   Predict the result, then test it by temporarily modifying `run_integration()`.

3. The wrapper uses `np.ascontiguousarray()` before passing arrays to C.
   Why? What would happen if you passed a transposed array without this?

4. Add a new wrapper function `get_state_at(states, step)` that extracts
   a single state row as a dict `{"q1": ..., "q2": ..., "dq1": ..., "dq2": ...}`.
