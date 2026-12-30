# 04 — Bug Diagnosis: Problem

## Task

Locate and document the memory bug using Valgrind and GDB.

### Step 1: Run Valgrind

```bash
# In WSL:
bash scripts/run_valgrind.sh
cat valgrind_out.txt | grep -A 10 'Invalid write'
```

Note:
- The source file and line number of the invalid write
- The size of the invalid write (bytes)
- The number of times it occurs

### Step 2: Run GDB

```bash
bash scripts/run_gdb.sh
cat gdb_session.txt
```

Note:
- The value of `i` when the watchpoint fires
- The call stack depth

### Step 3: Predict the Fix

Before looking at `src/dynamics_fixed.c`, write down the one-character
change that fixes the bug:

```
Buggy:  for (int i = 0; i ___ STATE_DIM; i++)
Fixed:  for (int i = 0; i ___ STATE_DIM; i++)
```

### Step 4: Verify

```bash
bash scripts/apply_fix.sh
```

All `pytest` tests should now pass.
