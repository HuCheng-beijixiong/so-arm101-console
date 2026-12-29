# PyInstaller spec: onefile SO-ARM101-Console.exe (simulated arm by default, no torch/lerobot/placo)
# Entry point is the PySide6 desktop shell; Qt WebEngine is collected via hiddenimports.
import os
from PyInstaller.utils.hooks import collect_all

ROOT = os.path.abspath(os.path.join(SPECPATH, "..", ".."))
H = os.path.join(ROOT, "harness")

datas = [
    (os.path.join(H, "webui", "static"), os.path.join("harness", "webui", "static")),
    (os.path.join(H, "webui", "icon.png"), os.path.join("harness", "webui")),
    (os.path.join(H, "robot_model", "so101_new_calib.urdf"), os.path.join("harness", "robot_model")),
    (os.path.join(H, "hand_eye_default.json"), "harness"),
    (os.path.join(H, ".env.example"), "harness"),
    (os.path.join(ROOT, "VERSION"), "."),
    (os.path.join(ROOT, "icon.png"), "."),
]
binaries = []
hiddenimports = [
    "PySide6.QtCore",
    "PySide6.QtGui",
    "PySide6.QtWidgets",
    "PySide6.QtNetwork",
    "PySide6.QtWebChannel",
    "PySide6.QtWebEngineCore",
    "PySide6.QtWebEngineWidgets",
    "PySide6.QtPrintSupport",
]
for pkg in ("PySide6", "PySide6_Addons", "PySide6_WebEngine", "shiboken6"):
    try:
        pkg_datas, pkg_binaries, pkg_hidden = collect_all(pkg)
    except Exception:
        continue
    datas += pkg_datas
    binaries += pkg_binaries
    hiddenimports += pkg_hidden

a = Analysis(
    [os.path.join(H, "desktop_app.py")],
    pathex=[ROOT],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    runtime_hooks=[],
    excludes=["torch", "lerobot", "placo", "tkinter", "matplotlib"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz, a.scripts, a.binaries, a.datas, [],
    name="SO-ARM101-Console",
    debug=False,
    strip=False,
    upx=False,
    console=False,
    icon=os.path.join(ROOT, "icon.png"),
)
