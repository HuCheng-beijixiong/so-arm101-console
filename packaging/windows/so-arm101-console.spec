# PyInstaller spec: onefile SO-ARM101-Console.exe (simulated arm by default, no torch/lerobot/placo)
import os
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

a = Analysis(
    [os.path.join(H, "__main__.py")],
    pathex=[ROOT],
    binaries=[],
    datas=datas,
    hiddenimports=[],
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
    console=True,
    icon=os.path.join(ROOT, "icon.png"),
)
