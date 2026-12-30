# 02 — ctypes Wrapper: Solution

## Answer 1: argtypes count

`integrate_trajectory` has **8 arguments** in both the C header and the
Python wrapper:
1. `state_out*`  2. `torque_out*`  3. `q_init*`  4. `dq_init*`
5. `torques_in*` 6. `dt`          7. `n_steps`  8. `params*`

## Answer 2: float32 effect

Passing `float32` gives **garbage or NaN** — each `float32` is 4 bytes,
but C reads it as a `double` (8 bytes), so adjacent values bleed into each
other. The integrator will immediately produce nonsensical angles.

## Answer 3: contiguous arrays

A transposed or sliced numpy array may be strided (non-contiguous in memory).
The C function expects a flat, sequential block of `double` values.
A non-contiguous array pointer would cause the C code to read the wrong
memory offsets between elements.

## Answer 4: get_state_at implementation

```python
def get_state_at(states: np.ndarray, step: int) -> dict:
    row = states[step]
    return {"q1": row[0], "q2": row[1], "dq1": row[2], "dq2": row[3]}
```
