# 01 — Setup: Solution

## Expected Build Output

```bash
$ make
gcc -Wall -Wextra -Wpedantic -fPIC -g -O0 -shared -lm \
    -o build/libdynamics_buggy.so src/dynamics.c
Built buggy library: build/libdynamics_buggy.so
gcc -Wall -Wextra -Wpedantic -fPIC -g -O0 -shared -lm \
    -o build/libdynamics_fixed.so src/dynamics_fixed.c
Built fixed library: build/libdynamics_fixed.so
Active library (BUGGY): build/libdynamics.so
```

## Answers to Questions

1. The C code compiles without errors because the off-by-one write is
   syntactically valid C — `deriv[4]` is legal syntax, but it is an
   out-of-bounds access that is only caught at runtime by Valgrind or ASAN.

2. `ROBOTDYN_LIB` selects which compiled `.so` file the ctypes wrapper loads:
   - `buggy` → `build/libdynamics_buggy.so`
   - `fixed` → `build/libdynamics_fixed.so`

3. RK4 makes **4 function evaluations** (k1, k2, k3, k4) per time step.
