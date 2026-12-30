#!/usr/bin/env bash
# =============================================================
# run_gdb.sh — Diagnose the off-by-one bug with GDB watchpoints
# =============================================================
# Run inside WSL.  Requires:
#   sudo apt install gdb python3-dbg
#   make    (builds libdynamics_buggy with -g -O0)
# =============================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "======================================================="
echo " GDB — Two-Link Arm Dynamics Watchpoint Session"
echo "======================================================="
echo "Strategy:"
echo "  1. Break at compute_derivatives()"
echo "  2. Set a hardware watchpoint on deriv[4] (out-of-bounds slot)"
echo "  3. Continue — GDB will trap the illegal write"
echo "  4. Inspect i, deriv[], and the call stack"
echo "======================================================="
echo ""

cd "$PROJECT_ROOT"
export ROBOTDYN_LIB=buggy

# Write the GDB command file
cat > /tmp/gdb_cmds.txt << 'EOF'
# Load the Python interpreter as the program under test
set pagination off
set confirm off
set breakpoint pending on

# Break at compute_derivatives in the shared library
break dynamics.c:compute_derivatives

run -c "
import sys, os, math, numpy as np
sys.path.insert(0, '.')
os.environ['ROBOTDYN_LIB'] = 'buggy'
from robotdyn.ctypes_wrapper import run_integration, DEFAULT_PARAMS
states, torques = run_integration(
    q_init=np.array([math.pi/2, math.pi/6]),
    dq_init=np.array([0.0, 0.0]),
    torques_in=np.zeros((79, 2)),
    dt=0.01,
    variant='buggy',
)
print('done')
"

# When compute_derivatives is hit, set a watchpoint on deriv[4]
commands 1
  watch deriv[4]
  continue
end

# When the watchpoint fires:
commands 2
  echo \n=== WATCHPOINT FIRED: deriv[4] was written ===\n
  print i
  print deriv[0]
  print deriv[1]
  print deriv[2]
  print deriv[3]
  backtrace
  echo \n=== Fix: change <= to < in the loop bound ===\n
  quit
end
EOF

gdb --batch --command=/tmp/gdb_cmds.txt python3 2>&1 | tee gdb_session.txt

echo ""
echo "GDB session log: $PROJECT_ROOT/gdb_session.txt"
