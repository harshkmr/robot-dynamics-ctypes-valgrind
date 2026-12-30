# 04 — Bug Diagnosis with Valgrind and GDB

## The Bug: Off-by-One Buffer Write

```c
/* In compute_derivatives(), src/dynamics.c */
for (int i = 0; i <= STATE_DIM; i++) {  /* STATE_DIM = 4 */
    (void)deriv[i];  /* deriv has 4 elements: valid indices 0,1,2,3 */
}                    /* When i==4: INVALID WRITE to deriv[4] */
```

## Why Compilers Miss This

- Syntactically legal C — no compile error or warning
- Address is on the **stack**, not heap — harder for sanitizers to catch
  without `-fsanitize=address`
- Adjacent stack memory may be unused padding — no immediate crash

## Valgrind Memcheck

Valgrind shadows every memory byte with **validity bits (V-bits)**.
When code accesses memory that Valgrind did not see allocated, it reports
an **"Invalid write"** with the exact source location.

```bash
valgrind --tool=memcheck --track-origins=yes ./program
# Output:
# ==PID== Invalid write of size 8
# ==PID==    at 0x...: compute_derivatives (dynamics.c:120)
```

## GDB Hardware Watchpoints

A hardware watchpoint tells the CPU to break execution the instant a
specific memory address is written. This is the most precise debugging
tool for silent memory corruption.

```gdb
(gdb) watch deriv[4]       # set watchpoint on the OOB slot
(gdb) continue             # run until the rogue write
# GDB breaks instantly with: print i  →  $1 = 4
```

## AddressSanitizer (Alternative)

```bash
gcc -fsanitize=address,undefined -g -O1 -shared -fPIC \
    -o build/libdynamics_asan.so src/dynamics.c
# ASAN will print a full stack trace at the point of violation
```
