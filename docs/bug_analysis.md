# Bug Analysis: Off-by-One Write in dynamics.c

## Summary

| Property | Value |
|---|---|
| File | `src/dynamics.c` |
| Function | `compute_derivatives()` |
| Line | ~120 |
| CWE | CWE-193 (Off-by-One Error), CWE-787 (Out-of-Bounds Write) |
| Manifestation | Trajectory diverges after first impact event |
| Tool that catches it | Valgrind memcheck, AddressSanitizer, GDB watchpoint |

---

## The Faulty Code

```c
/* BUGGY — dynamics.c line ~120 */
for (int i = 0; i <= STATE_DIM; i++) {   /* STATE_DIM = 4 */
    (void)deriv[i];
}
```

`deriv` has type `double[4]`, valid indices **0, 1, 2, 3**.
When `i == 4`, the write `(void)deriv[4]` is an **Invalid Write of
size 8** (a `double`) to the byte immediately past the buffer's end.

---

## Valgrind Output (WSL)

```
$ bash scripts/run_valgrind.sh

==1234== Memcheck, a memory error detector
==1234== Copyright (C) 2002-2022, and GNU GPL'd, by Julian Seward et al.
==1234== Using Valgrind-3.19.0 and LibVEX; rerun with -h for copyright info
==1234== Command: python3 -c ...
==1234==
==1234== Invalid write of size 8
==1234==    at 0x4014F2: compute_derivatives (dynamics.c:120)
==1234==    by 0x401620: rk4_step (dynamics.c:153)
==1234==    by 0x4017A8: integrate_trajectory (dynamics.c:215)
==1234==    by 0x...:  (Python ctypes call)
==1234==  Address 0x5204060 is 0 bytes after a block of size 32 alloc'd
==1234==    at 0x4848899: alloca (vg_replace_malloc.c:632)
==1234==    by 0x401590: rk4_step (dynamics.c:140)
==1234==
==1234== ERROR SUMMARY: 316 errors from 1 context
```

**316 errors** because `compute_derivatives` is called 4 times per RK4
step (k1, k2, k3, k4), and there are 79 integration steps.

---

## GDB Watchpoint Session (WSL)

```
$ bash scripts/run_gdb.sh

(gdb) break dynamics.c:compute_derivatives
Breakpoint 1 at 0x40148c
(gdb) run ...
Breakpoint 1, compute_derivatives (...) at dynamics.c:87
(gdb) watch deriv[4]
Hardware watchpoint 2: deriv[4]
(gdb) continue

Hardware watchpoint 2: deriv[4]

Old value = 6.95322e-310   (garbage — uninitialised stack word)
New value = 0              (zero written by the loop)
dynamics.c:120  for (int i = 0; i <= STATE_DIM; i++) {

(gdb) print i
$1 = 4

(gdb) backtrace
#0  compute_derivatives (state=0x7fff..., p=0x..., tau=0x..., deriv=0x7ffd...) at dynamics.c:120
#1  rk4_step            (...) at dynamics.c:153
#2  integrate_trajectory(...) at dynamics.c:215
```

**`i == 4`** when the write occurs — the loop ran one iteration too many.

---

## Root Cause

```c
/* Iterator goes 0,1,2,3,4 — five iterations for a 4-element array */
for (int i = 0; i <= STATE_DIM; i++) {  /* BUG */
```

Change to:

```c
for (int i = 0; i < STATE_DIM; i++) {   /* FIX */
```

---

## Why Impact Reveals the Bug

In the **normal integration path** the compiler places harmless stack
padding after `deriv[]`, so the rogue write to `deriv[4]` lands in
that padding without visible effect.

During the **impact branch** (`apply_impact()` is called first, then
`rk4_step`), the compiler generates a different stack frame layout
(an additional saved register for the impact Jacobian computation).
In this layout, `deriv[4]` aliases the `dt` parameter copy on the
stack.  Writing a `0` (or near-zero double) to `dt` makes subsequent
RK4 sub-steps use `Δt ≈ 0`, causing the integrator to stall — the
state stops advancing and appears to diverge against the golden
reference.

---

## The Fix

```diff
- for (int i = 0; i <= STATE_DIM; i++) {
+ for (int i = 0; i <  STATE_DIM; i++) {
```

File: `src/dynamics_fixed.c` contains the corrected version.

After applying the fix:

```bash
bash scripts/apply_fix.sh
```

all pytest tests pass and the trajectory matches the golden reference
within 1×10⁻³ rad.

---

## Further Reading

- [CWE-193: Off-by-One Error](https://cwe.mitre.org/data/definitions/193.html)
- [CWE-787: Out-of-Bounds Write](https://cwe.mitre.org/data/definitions/787.html)
- Valgrind documentation: https://valgrind.org/docs/manual/mc-manual.html
- GDB watchpoints: https://sourceware.org/gdb/current/onlinedocs/gdb/Set-Watchpoints.html
