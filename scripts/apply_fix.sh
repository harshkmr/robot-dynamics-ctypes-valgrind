#!/usr/bin/env bash
# =============================================================
# apply_fix.sh — Swap the active library to the fixed version
# =============================================================
# After running valgrind or gdb to diagnose the bug,
# run this script to rebuild with the fixed source and verify.
# =============================================================

set -euo pipefail
cd "$(dirname "$0")/.."

echo "[apply_fix] Rebuilding with fixed dynamics.c ..."
cp src/dynamics_fixed.c src/dynamics.c
make clean && make

echo "[apply_fix] Generating golden reference files ..."
python3 scripts/generate_golden.py

echo "[apply_fix] Running test suite ..."
python3 -m pytest tests/ -v

echo ""
echo "✅  Fix applied and verified.  All tests should pass now."
