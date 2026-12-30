#!/usr/bin/env bash
# =============================================================
# run_valgrind.sh — Diagnose the off-by-one bug with Valgrind
# =============================================================
# Run this script inside WSL (Ubuntu).
# Prerequisites:
#   sudo apt install valgrind python3-pip
#   pip3 install numpy pillow scipy
#   make          (builds libdynamics_buggy.so)
# =============================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "======================================================="
echo " Valgrind — Two-Link Arm Dynamics Bug Diagnosis"
echo "======================================================="
echo "Project root : $PROJECT_ROOT"
echo "Library      : build/libdynamics_buggy.so (with bug)"
echo "Expected     : 'Invalid write of size 8' in compute_derivatives()"
echo "======================================================="
echo ""

export ROBOTDYN_LIB=buggy

cd "$PROJECT_ROOT"

valgrind \
    --tool=memcheck \
    --leak-check=full \
    --track-origins=yes \
    --show-leak-kinds=all \
    --read-var-info=yes \
    --error-exitcode=42 \
    --log-file=valgrind_out.txt \
    python3 -c "
import sys, os
sys.path.insert(0, '.')
os.environ['ROBOTDYN_LIB'] = 'buggy'
from robotdyn.ctypes_wrapper import run_integration, DEFAULT_PARAMS
import numpy as np
import math
states, torques = run_integration(
    q_init=np.array([math.pi/2, math.pi/6]),
    dq_init=np.array([0.0, 0.0]),
    torques_in=np.zeros((79, 2)),
    dt=0.01,
    variant='buggy',
)
print('Integration complete. Rows:', len(states))
"
EXIT=$?

echo ""
echo "--- Valgrind summary ---"
grep -A5 'ERROR SUMMARY' valgrind_out.txt || true
echo ""
echo "Full log: $PROJECT_ROOT/valgrind_out.txt"

if [ $EXIT -eq 42 ]; then
    echo "❌ Valgrind found memory errors (as expected for the buggy version)."
    echo "   See valgrind_out.txt for details."
else
    echo "✅ Valgrind found no errors."
fi

exit 0  # Don't fail the script; this is a diagnostic, not a gate
