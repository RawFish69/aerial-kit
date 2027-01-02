"""Pytest configuration for sim_py tests."""

import os

# Prevent OpenBLAS multi-thread futex contention on small dense linear solves
# (e.g., piecewise minimum-snap KKT systems) during headless test runs.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
