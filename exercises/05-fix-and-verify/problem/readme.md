# 05 — Fix and Verify: Problem

## Task

1. Apply the fix: `bash scripts/apply_fix.sh`

2. Run the full test suite:
   ```bash
   ROBOTDYN_LIB=fixed pytest tests/ -v --tb=short
   ```

3. Generate both plots:
   ```bash
   python -m robotdyn.replay --variant buggy --plot
   python -m robotdyn.replay --variant fixed --plot
   ```
   Describe in one sentence what changes between the two plots.

4. Run Valgrind on the **fixed** library and confirm zero errors:
   ```bash
   ROBOTDYN_LIB=fixed bash scripts/run_valgrind.sh
   ```

5. **Reflection**: The fix was a single character change (`<=` to `<`).
   What software engineering practices would have prevented this bug
   from being introduced in the first place?
