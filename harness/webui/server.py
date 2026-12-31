"""SO-ARM101 控制台后端（Python 标准库 http.server，无需 FastAPI）。

  python -m harness.webui.server                 # 只启动后端，浏览器打开 http://127.0.0.1:8765
  python -m harness.webui.server --app           # 启动后端并打开 UI 窗口；窗口关掉后后端干净退出
  python -m harness.desktop_app                  # 独立 PySide6 桌面窗口（推荐）

安全：只监听 127.0.0.1；启动时永远是【模拟机械臂】，切真机要在界面上二次确认。
"""
from __future__ import annotations

import argparse
import json
import mimetypes
import os
import signal
import socket
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from harness.paths import default_serial_port, ensure_user_dirs, resource_dir  # noqa: E402
from harness.webui.controller import ApiError, Controller  # noqa: E402

STATIC_DIR = resource_dir() / "webui" / "static"
DEFAULT_PORT = 8765
HEARTBEAT_TIMEOUT_S = 20.0   # 窗口打开过之后，这么久没有心跳就认为窗口已关


class App:
    def __init__(self, controller: Controller, exit_with_window: bool):
        self.c = controller
        self.exit_with_window = exit_with_window
        self.last_heartbeat = None
        self.seen_window = False
        self.shutdown_requested = threading.Event()
        self.shutdown_reason = None

    def request_shutdown(self, reason: str):
        if not self.shutdown_requested.is_set():
            self.shutdown_reason = reason
            print(f"[控制台] 关闭：{reason}", flush=True)
        self.shutdown_requested.set()


def make_handler(app: App):
    class Handler(BaseHTTPRequestHandler):
        server_version = "SOARM101Console/1.0"

        def log_message(self, fmt, *args):  # 静默静态资源和轮询
            pass

        # ---- helpers ----
        def _json(self, obj, code=200):
            body = json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0:
                return {}
            try:
                d = json.loads(self.rfile.read(n).decode() or "{}")
                return d if isinstance(d, dict) else {}
            except json.JSONDecodeError:
                return {}

        def _local_ok(self) -> bool:
            # 防 DNS rebinding：Host 必须是本机
            host = (self.headers.get("Host") or "").split(":")[0]
            return host in ("127.0.0.1", "localhost", "[::1]")

        def _static(self, path):
            rel = "index.html" if path in ("/", "") else path.lstrip("/")
            f = (STATIC_DIR / rel).resolve()
            if not str(f).startswith(str(STATIC_DIR.resolve())) or not f.is_file():
                self.send_error(404)
                return
            data = f.read_bytes()
            ctype = mimetypes.guess_type(str(f))[0] or "application/octet-stream"
            if ctype.startswith("text/") or ctype in ("application/javascript",):
                ctype += "; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        # ---- GET ----
        def do_GET(self):
            if not self._local_ok():
                self.send_error(403)
                return
            path = urlparse(self.path).path
            if path == "/api/status":
                st = app.c.status()
                st["exit_with_window"] = app.exit_with_window
                self._json(st)
            elif path == "/api/ping":
                self._json({"app": "soarm101-console", "pid": os.getpid()})
            elif path == "/api/llm_settings":
                self._json({"ok": True, **app.c.llm_settings()})
            elif path == "/api/cameras":
                self._json({"ok": True, **app.c.list_cameras()})
            elif path == "/api/hand_eye":
                self._json({"ok": True, **app.c.hand_eye_status()})
            elif path == "/api/hand_eye/session":
                self._json(app.c.calibration_session())
            elif path == "/api/hand_eye/fk":
                self._json({"ok": True, **app.c.live_fk_mm(), "torque": app.c.torque_status()})
            elif path == "/api/hand_eye/capture.jpg":
                qs = parse_qs(urlparse(self.path).query)
                overlay = (qs.get("overlay") or ["1"])[0] not in ("0", "false", "False")
                try:
                    jpeg = app.c.calibration_jpeg(overlay=overlay)
                except ApiError as e:
                    self._json({"ok": False, "error": str(e)}, e.code)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpeg)
            elif path == "/api/camera.jpg":
                jpeg, _ = app.c.camera.latest_jpeg()
                if jpeg is None or not app.c.camera_enabled:
                    self.send_error(503, "no frame")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpeg)
            elif path == "/api/camera.mjpg":
                self._mjpeg()
            elif path.startswith("/api/"):
                self.send_error(404)
            else:
                self._static(path)

        def _mjpeg(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last_seq = -1
            try:
                while not app.shutdown_requested.is_set():
                    jpeg, seq = app.c.camera.latest_jpeg()
                    if jpeg is not None and seq != last_seq and app.c.camera_enabled:
                        last_seq = seq
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                        self.wfile.flush()
                    time.sleep(0.06)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        # ---- POST ----
        def do_POST(self):
            if not self._local_ok():
                self.send_error(403)
                return
            path = urlparse(self.path).path
            body = self._body()
            c = app.c
            try:
                if path == "/api/chat":
                    c.submit_instruction(str(body.get("text", "")))
                    self._json({"ok": True})
                elif path == "/api/execute":
                    c.execute_pending(str(body.get("plan_id", "")))
                    self._json({"ok": True})
                elif path == "/api/cancel":
                    c.cancel_pending(body.get("plan_id"))
                    self._json({"ok": True})
                elif path == "/api/stop":
                    self._json({"ok": True, **c.stop()})
                elif path == "/api/home":
                    c.home()
                    self._json({"ok": True})
                elif path == "/api/mode":
                    c.switch_mode(str(body.get("mode", "")), bool(body.get("confirm")))
                    self._json({"ok": True})
                elif path == "/api/hand_eye":
                    self._json(c.import_hand_eye(body))
                elif path == "/api/hand_eye/test":
                    self._json(c.test_hand_eye(body))
                elif path == "/api/hand_eye/capture":
                    self._json(c.capture_calibration_frame())
                elif path == "/api/hand_eye/detect":
                    self._json(c.detect_calibration_grid(body))
                elif path == "/api/hand_eye/points":
                    self._json(c.update_calibration_points(body))
                elif path == "/api/hand_eye/sample":
                    self._json(c.capture_calibration_pose(body))
                elif path == "/api/hand_eye/solve":
                    self._json(c.solve_calibration(body))
                elif path == "/api/hand_eye/save":
                    self._json(c.save_calibration_session(body))
                elif path == "/api/hand_eye/reset":
                    self._json(c.reset_hand_eye())
                elif path == "/api/hand_eye/torque":
                    if "enabled" not in body:
                        raise ApiError("请提供 enabled", 400)
                    self._json(c.set_torque(bool(body.get("enabled"))))
                elif path == "/api/camera":
                    if "device" not in body and "enabled" not in body:
                        raise ApiError("请提供 enabled 或 device", 400)
                    if "device" in body:
                        c.select_camera(body.get("device"))
                    if "enabled" in body:
                        c.set_camera(bool(body.get("enabled")))
                    self._json({"ok": True, **c.list_cameras()})
                elif path == "/api/llm_settings":
                    self._json({"ok": True, **c.save_llm_settings(body)})
                elif path == "/api/llm_test":
                    self._json(c.test_llm_settings(body))
                elif path == "/api/heartbeat":
                    app.last_heartbeat = time.time()
                    app.seen_window = True
                    self._json({"ok": True})
                elif path == "/api/window_closed":
                    # 页面关闭事件（sendBeacon）。刷新页面也会触发，所以只在没有新心跳时才关。
                    if app.exit_with_window:
                        t = time.time()
                        threading.Timer(4.0, _close_if_no_heartbeat, args=(app, t)).start()
                    self._json({"ok": True})
                elif path == "/api/quit":
                    app.request_shutdown("界面点击了退出")
                    self._json({"ok": True})
                else:
                    self.send_error(404)
            except ApiError as e:
                self._json({"ok": False, "error": str(e)}, e.code)
            except Exception as e:  # noqa: BLE001
                self._json({"ok": False, "error": f"服务器错误：{e}"}, 500)

    return Handler


def _close_if_no_heartbeat(app: App, t_closed: float):
    if app.last_heartbeat is None or app.last_heartbeat < t_closed:
        app.request_shutdown("窗口已关闭")


def _watchdog(app: App):
    while not app.shutdown_requested.wait(2.0):
        if app.exit_with_window and app.seen_window and app.last_heartbeat:
            if time.time() - app.last_heartbeat > HEARTBEAT_TIMEOUT_S:
                app.request_shutdown("窗口心跳超时")


def port_in_use(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.5)
        return s.connect_ex(("127.0.0.1", port)) == 0


def find_free_port(preferred: int, span: int = 20) -> int:
    for p in range(preferred, preferred + span):
        if not port_in_use(p):
            return p
    raise RuntimeError(f"找不到空闲端口（试了 {preferred}..{preferred + span - 1}）")


def _try_pywebview(url: str, app: App) -> bool:
    """Run pywebview on the current (main) thread. Returns False if unavailable."""
    try:
        import webview  # type: ignore[import-not-found]
    except Exception as e:  # noqa: BLE001
        print(f"[控制台] pywebview 未安装（{e}），改用系统浏览器", flush=True)
        return False

    def _on_closed():
        app.request_shutdown("窗口已关闭")

    try:
        window = webview.create_window("SO-ARM101 Console", url, width=1440, height=900)
        try:
            window.events.closed += _on_closed
        except Exception:  # noqa: BLE001
            pass
        webview.start()
        app.request_shutdown("窗口已关闭")
        return True
    except Exception as e:  # noqa: BLE001
        print(f"[控制台] pywebview 启动失败（{e}），改用系统浏览器", flush=True)
        return False


def main(argv=None):
    ensure_user_dirs()
    p = argparse.ArgumentParser(description="SO-ARM101 控制台（图形前端）")
    p.add_argument("--http-port", type=int, default=DEFAULT_PORT)
    p.add_argument("--app", action="store_true",
                   help="打开 UI 窗口（pywebview 或系统浏览器），窗口关闭后后端退出")
    p.add_argument("--no-browser", action="store_true", help="即使 --app 也不打开窗口")
    p.add_argument("--mock-llm", action="store_true", help="不调用 LLM，用内置固定计划")
    p.add_argument("--port", default=None, help=f"真机串口（默认 {default_serial_port()}）")
    p.add_argument("--id", default="my_follower", help="校准 id")
    p.add_argument("--max-step", type=float, default=None)
    p.add_argument("--no-camera", action="store_true")
    p.add_argument("--camera-device", default=None)
    p.add_argument("--no-return-on-exit", action="store_true")
    args = p.parse_args(argv)

    try:
        port = find_free_port(args.http_port)
    except RuntimeError as e:
        print(f"[控制台] {e}", flush=True)
        return 3
    if port != args.http_port:
        print(f"[控制台] 端口 {args.http_port} 占用，改用 {port}", flush=True)

    controller = Controller(
        port=args.port, robot_id=args.id, mock_llm=args.mock_llm, max_step=args.max_step,
        camera_enabled=False if args.no_camera else None,
        camera_device_=args.camera_device, return_on_exit=not args.no_return_on_exit,
    )
    app = App(controller, exit_with_window=args.app)
    httpd = ThreadingHTTPServer(("127.0.0.1", port), make_handler(app))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, name="http", daemon=True).start()
    threading.Thread(target=_watchdog, args=(app,), name="watchdog", daemon=True).start()
    url = f"http://127.0.0.1:{port}"
    print(f"[控制台] 后端已启动：{url}  （模拟机械臂模式，LLM: {controller._llm_name()}）", flush=True)

    def on_signal(signum, frame):
        app.request_shutdown(f"收到信号 {signum}")

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, on_signal)

    try:
        if args.app and not args.no_browser:
            time.sleep(0.3)
            if not _try_pywebview(url, app):
                webbrowser.open(url)
                while not app.shutdown_requested.wait(0.5):
                    pass
        else:
            while not app.shutdown_requested.wait(0.5):
                pass
    finally:
        controller.shutdown()
        httpd.shutdown()
        print("[控制台] 已退出", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
