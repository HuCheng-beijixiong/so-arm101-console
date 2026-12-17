"""Writable per-user paths for packaged installs; project-local paths in source/dev mode.

Packaged / frozen (PyInstaller, /opt/so-arm101-console, …):
  Linux:   ~/.config/so-arm101-console/          (.env, settings)
           ~/.local/share/so-arm101-console/logs
  Windows: %APPDATA%/SO-ARM101-Console/          (.env, settings, logs/)

Dev (running from a source checkout): project-local harness/.env and harness/logs/.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

APP_NAME = "so-arm101-console"
APP_NAME_WIN = "SO-ARM101-Console"

# Package root (harness/) — works in source, installed site-packages, and PyInstaller.
PACKAGE_DIR = Path(__file__).resolve().parent


def is_packaged() -> bool:
    """True when running as a frozen binary or from a system install tree."""
    if getattr(sys, "frozen", False):
        return True
    if os.environ.get("SO_ARM101_PACKAGED", "").strip().lower() in ("1", "true", "yes", "on"):
        return True
    # Debian/opt install marker
    try:
        resolved = PACKAGE_DIR.resolve()
        if str(resolved).startswith("/opt/so-arm101-console"):
            return True
    except OSError:
        pass
    return False


def resource_dir() -> Path:
    """Directory that holds bundled read-only assets (URDF, static UI)."""
    if getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"):
        return Path(sys._MEIPASS) / "harness"
    return PACKAGE_DIR


def config_dir() -> Path:
    if not is_packaged():
        return PACKAGE_DIR
    if sys.platform == "win32":
        base = Path(os.environ.get("APPDATA") or (Path.home() / "AppData" / "Roaming"))
        return base / APP_NAME_WIN
    xdg = os.environ.get("XDG_CONFIG_HOME")
    return (Path(xdg) if xdg else Path.home() / ".config") / APP_NAME


def data_dir() -> Path:
    if not is_packaged():
        return PACKAGE_DIR
    if sys.platform == "win32":
        return config_dir()
    xdg = os.environ.get("XDG_DATA_HOME")
    return (Path(xdg) if xdg else Path.home() / ".local" / "share") / APP_NAME


def env_path() -> Path:
    return config_dir() / ".env"


def log_dir() -> Path:
    if not is_packaged():
        return PACKAGE_DIR / "logs"
    return data_dir() / "logs"


def ensure_user_dirs() -> None:
    """Create config/log dirs when packaged so .env writes and logging succeed."""
    if not is_packaged():
        return
    config_dir().mkdir(parents=True, exist_ok=True)
    log_dir().mkdir(parents=True, exist_ok=True)


def default_serial_port() -> str:
    if sys.platform == "win32":
        return os.environ.get("SO_ARM101_PORT") or "COM3"
    return os.environ.get("SO_ARM101_PORT") or "/dev/ttyACM0"


def default_camera_device():
    """OpenCV-friendly default: int index on Windows; /dev/video0 or 0 on Linux."""
    env = os.environ.get("CAMERA_DEVICE")
    if env:
        return env
    if sys.platform == "win32":
        return "0"
    return "/dev/video0"
