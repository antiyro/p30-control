#!/usr/bin/env python3
"""Entry point: ``/usr/bin/python3 -B scripts/p30-chassis/p30ctl.py MODE ...``.

See README.md. ``--help`` and ``--dry-run`` open nothing.
"""

import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from p30chassis.cli import main  # noqa: E402

if __name__ == "__main__":
    code = main()
    try:
        sys.stdout.flush()
    except (OSError, ValueError):
        sys.stdout = None  # broken pipe: the evidence file holds every record
    sys.exit(code)
