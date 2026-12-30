"""
robotdyn — Two-Link Planar Robot Arm Dynamics Replay

Package layout:
    frame_loader      Load PNG frame sequences from disk
    angle_extractor   Estimate joint angles from rendered frames
    ctypes_wrapper    Bridge to the C dynamics shared library
    replay            Full pipeline: load → extract → integrate → compare
    plotting          Reproduce Figure 4 (torque + end-effector traces)

Heavy dependencies (scipy, matplotlib) are imported lazily — only when
the functions that need them are actually called.  Importing `robotdyn`
or `robotdyn.ctypes_wrapper` alone does not pull in those packages.
"""

# Expose only the lightweight ctypes API at the top level.
# Use explicit imports inside each module for heavier dependencies.
from .ctypes_wrapper import run_integration, ArmParams, DEFAULT_PARAMS

__all__ = ["run_integration", "ArmParams", "DEFAULT_PARAMS"]
__version__ = "0.1.0"
