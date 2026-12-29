"""python -m harness  →  PySide6 桌面控制台（默认模拟机械臂）。

无界面 / 浏览器调试请用：python -m harness.webui.server
"""
from __future__ import annotations

from harness.desktop_app import main

raise SystemExit(main())
