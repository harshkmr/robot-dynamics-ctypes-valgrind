"""Setup configuration for the robotdyn package."""
from setuptools import setup, find_packages

setup(
    name="robotdyn",
    version="0.1.0",
    description="Two-link robot arm dynamics replay with ctypes C integrator",
    packages=find_packages(),
    python_requires=">=3.10",
    install_requires=[
        "numpy>=1.24",
        "Pillow>=10.0",
        "matplotlib>=3.7",
        "scipy>=1.11",
    ],
    extras_require={
        "dev": [
            "pytest>=7.0",
            "pytest-cov",
        ],
        "cv": [
            "opencv-python>=4.8",
        ],
    },
)
