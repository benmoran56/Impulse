"""Pytest configuration: make the single-file ``impulse`` library importable.

The library is a single module at the repo root with no packaging step; this
puts that root on ``sys.path`` so ``tests/`` can ``import impulse`` whether
or not the package happens to be installed.
"""
import sys
from pathlib import Path

_ROOT = str(Path(__file__).resolve().parent)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)
