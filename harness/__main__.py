"""python -m harness  →  desktop console (simulated arm by default).

When frozen (PyInstaller), defaults to --app so double-click opens a UI window.
"""
from __future__ import annotations

import sys


def _argv():
    argv = list(sys.argv[1:])
    frozen = getattr(sys, "frozen", False)
    if frozen and "--app" not in argv and "--no-browser" not in argv:
        # Desktop double-click: open UI. CI smoke tests pass --no-browser.
        argv = ["--app", *argv]
    return argv


from harness.webui.server import main

raise SystemExit(main(_argv()))
