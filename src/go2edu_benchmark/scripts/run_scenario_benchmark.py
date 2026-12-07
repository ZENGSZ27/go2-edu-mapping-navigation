#!/usr/bin/env python3
"""CLI wrapper for go2edu_benchmark.runner."""

import os
import sys

# Allow direct execution from source tree before/alongside colcon install
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_ROOT = os.path.normpath(os.path.join(_SCRIPT_DIR, '..'))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from go2edu_benchmark.runner import main  # noqa: E402

if __name__ == '__main__':
    raise SystemExit(main())
