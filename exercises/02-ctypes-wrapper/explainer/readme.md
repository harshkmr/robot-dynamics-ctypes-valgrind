# 02 — Python ctypes Wrapper

## What ctypes Does

`ctypes` is a Python standard-library module that loads compiled C shared
libraries (`.so` on Linux, `.dll` on Windows) and calls their functions
directly from Python — without writing any C extension code.

## The Three Critical Steps

### 1. Load the library
```python
import ctypes
lib = ctypes.CDLL("build/libdynamics_buggy.so")
```

### 2. Declare argument and return types
```python
lib.integrate_trajectory.restype  = ctypes.c_int
lib.integrate_trajectory.argtypes = [
    ctypes.POINTER(ctypes.c_double),  # state_out
    ...
]
```
Without this step, ctypes defaults to 32-bit `int` for all types —
on 64-bit systems this truncates 64-bit pointers and causes segfaults.

### 3. Pass numpy arrays as C pointers
```python
arr = np.zeros(4, dtype=np.float64)   # must be float64, C_CONTIGUOUS
ptr = arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
lib.some_function(ptr, ...)
```

## Common Pitfalls

| Pitfall | Symptom | Fix |
|---|---|---|
| Missing `argtypes` | Segfault on 64-bit | Always declare argtypes |
| `float32` instead of `float64` | Wrong values | Use `dtype=np.float64` |
| Non-contiguous array | Corrupted reads | Call `np.ascontiguousarray()` |
| Temporary pointer freed by GC | Rare crash | Hold a reference |

## The ArmParams Struct

```python
class ArmParams(ctypes.Structure):
    _fields_ = [
        ("m1",  ctypes.c_double),
        ("m2",  ctypes.c_double),
        # ... 9 more fields matching dynamics.h exactly
    ]
```
The `_fields_` list **must match `dynamics.h` exactly** — same field order,
same types. Any mismatch corrupts all subsequent reads.
