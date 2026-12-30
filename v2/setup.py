"""Setup configuration for the robotdyn v2 package with automatic C build."""
from __future__ import annotations

import os
import shutil
import subprocess
from setuptools import Extension, find_packages, setup
from setuptools.command.build_ext import build_ext


class MakeBuildExt(build_ext):
    """Custom build_ext that invokes `make` to compile the C shared libraries."""

    def run(self) -> None:
        root_dir = os.path.dirname(os.path.abspath(__file__))
        subprocess.check_call(["make"], cwd=root_dir)

        build_dir = os.path.join(root_dir, "build")
        pkg_dir = os.path.join(self.build_lib, "robotdyn")
        os.makedirs(pkg_dir, exist_ok=True)

        for fname in os.listdir(build_dir):
            if fname.startswith("libdynamics") and fname.endswith((".so", ".dll")):
                shutil.copy2(os.path.join(build_dir, fname), os.path.join(pkg_dir, fname))


setup(
    name="robotdyn",
    version="2.1.0",
    description="Two-link robot arm dynamics replay with ctypes C integrator, OpenCV/Kalman, and animation",
    packages=find_packages(),
    python_requires=">=3.10",
    ext_modules=[Extension("robotdyn._native_trigger", sources=[])],
    cmdclass={"build_ext": MakeBuildExt},
    install_requires=[
        "numpy>=1.24",
        "Pillow>=10.0",
        "matplotlib>=3.7",
        "opencv-python-headless>=4.8",
    ],
    extras_require={
        "dev": [
            "pytest>=7.0",
            "pytest-cov",
        ],
    },
)
