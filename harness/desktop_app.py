"""SO-ARM101 独立桌面窗口（PySide6 / Qt WebEngine）。

  python -m harness.desktop_app                 # 原生窗口，不依赖 Chrome / Edge
  python -m harness.desktop_app --mock-llm
  python -m harness.desktop_app --no-browser    # 只起后端（CI / 调试）
  python -m harness.webui.server                # 无界面后端，自行用浏览器打开

后端仍是 harness.webui.server，只监听 127.0.0.1。
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from typing import Mapping
from urllib.parse import urlparse

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from harness.paths import default_serial_port, ensure_user_dirs, resource_dir  # noqa: E402
from harness.webui.controller import Controller  # noqa: E402
from harness.webui.server import (  # noqa: E402
    DEFAULT_PORT,
    App,
    find_free_port,
    make_handler,
)

APP_PING_ID = "soarm101-console"
WINDOW_TITLE = "SO-ARM101 控制台"
DEFAULT_WIDTH = 1440
DEFAULT_HEIGHT = 900
MIN_WIDTH = 1024
MIN_HEIGHT = 680
LOCAL_HOSTS = frozenset({"127.0.0.1", "localhost", "::1", "[::1]"})
BACKEND_READY_TIMEOUT_S = 20.0


class DesktopAppError(RuntimeError):
    """桌面壳启动或后端就绪失败。"""


def resolve_preferred_port(
    http_port: int | None = None,
    env: Mapping[str, str] | None = None,
) -> int:
    """CLI --http-port 优先，否则 SOARM_CONSOLE_PORT，否则 8765。"""
    if http_port is not None:
        port = int(http_port)
    else:
        raw = str((env if env is not None else os.environ).get("SOARM_CONSOLE_PORT") or "").strip()
        if raw:
            try:
                port = int(raw)
            except ValueError as e:
                raise DesktopAppError(f"SOARM_CONSOLE_PORT 不是有效端口：{raw}") from e
        else:
            port = DEFAULT_PORT
    if not (1 <= port <= 65535):
        raise DesktopAppError(f"端口超出范围：{port}")
    return port


def pick_listen_port(preferred: int, finder=find_free_port) -> int:
    """优先 preferred；被占用时向后找空闲端口。"""
    return int(finder(int(preferred)))


def console_url(port: int, host: str = "127.0.0.1") -> str:
    return f"http://{host}:{int(port)}"


def ping_url(port: int, host: str = "127.0.0.1") -> str:
    return f"{console_url(port, host)}/api/ping"


def is_local_console_host(host: str | None) -> bool:
    if not host:
        return False
    h = host.strip().lower()
    if h.startswith("[") and h.endswith("]"):
        h = h[1:-1]
    return h in LOCAL_HOSTS or h == "::1"


def should_open_externally(url: str) -> bool:
    """非本机的 http(s) 链接交给系统浏览器，避免控制台窗口被带走。"""
    try:
        parsed = urlparse(str(url).strip())
    except Exception:  # noqa: BLE001
        return False
    if parsed.scheme.lower() not in ("http", "https"):
        return False
    return not is_local_console_host(parsed.hostname)


def wait_for_backend(
    port: int,
    timeout_s: float = BACKEND_READY_TIMEOUT_S,
    interval_s: float = 0.1,
    opener=None,
    expected_app: str = APP_PING_ID,
) -> dict:
    """等到 /api/ping 返回 app == soarm101-console。"""
    url = ping_url(port)
    deadline = time.monotonic() + float(timeout_s)
    last_error = "尚未响应"
    open_url = opener or urllib.request.urlopen
    while time.monotonic() < deadline:
        try:
            with open_url(url, timeout=0.6) as resp:
                raw = resp.read()
            data = json.loads(raw.decode("utf-8") if isinstance(raw, (bytes, bytearray)) else raw)
            if isinstance(data, dict) and data.get("app") == expected_app:
                return data
            last_error = f"ping 返回异常：{data!r}"
        except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, OSError, ValueError) as e:
            last_error = str(e)
        time.sleep(max(0.01, float(interval_s)))
    raise DesktopAppError(
        f"后端在 {timeout_s:g} 秒内没有就绪（{url}）：{last_error}"
    )


def icon_candidates() -> list[Path]:
    roots = [resource_dir() / "webui" / "icon.png", resource_dir().parent / "icon.png"]
    if getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"):
        meipass = Path(sys._MEIPASS)
        roots.extend([meipass / "icon.png", meipass / "harness" / "webui" / "icon.png"])
    seen: set[Path] = set()
    out: list[Path] = []
    for p in roots:
        try:
            rp = p.resolve()
        except OSError:
            rp = p
        if rp in seen:
            continue
        seen.add(rp)
        out.append(p)
    return out


def find_icon_path() -> Path | None:
    for p in icon_candidates():
        if p.is_file():
            return p
    return None


def _linux_needs_no_sandbox(env: Mapping[str, str] | None = None) -> bool:
    env = env if env is not None else os.environ
    flag = str(env.get("QTWEBENGINE_DISABLE_SANDBOX") or "").strip().lower()
    if flag in ("1", "true", "yes", "on"):
        return True
    if hasattr(os, "geteuid") and os.geteuid() == 0:
        return True
    if Path("/.dockerenv").exists():
        return True
    try:
        cgroup = Path("/proc/1/cgroup").read_text(encoding="utf-8", errors="ignore")
    except OSError:
        cgroup = ""
    markers = ("docker", "lxc", "containerd", "kubepods", "podman")
    if any(m in cgroup for m in markers):
        return True
    try:
        userns = Path("/proc/sys/kernel/unprivileged_userns_clone").read_text(encoding="utf-8").strip()
        if userns == "0":
            return True
    except OSError:
        pass
    return False


def _linux_needs_disable_gpu(env: Mapping[str, str] | None = None) -> bool:
    env = env if env is not None else os.environ
    platform = str(env.get("QT_QPA_PLATFORM") or "").strip().lower()
    if platform in ("offscreen", "minimal", "vnc"):
        return True
    if not env.get("DISPLAY") and not env.get("WAYLAND_DISPLAY"):
        return True
    if sys.platform.startswith("linux") and not Path("/dev/dri").exists():
        return True
    return False


def configure_webengine_environment(env: dict[str, str] | None = None) -> dict[str, str]:
    """Linux 容器 / Wayland / 无 GPU 时给 Chromium 一组安全回退标志。"""
    target = os.environ if env is None else env
    existing = [f for f in str(target.get("QTWEBENGINE_CHROMIUM_FLAGS") or "").split() if f]
    extra: list[str] = []
    if sys.platform.startswith("linux"):
        extra.append("--disable-dev-shm-usage")
        if _linux_needs_no_sandbox(target):
            extra.append("--no-sandbox")
            target.setdefault("QTWEBENGINE_DISABLE_SANDBOX", "1")
        if _linux_needs_disable_gpu(target):
            extra.append("--disable-gpu")
    merged: list[str] = []
    for flag in existing + extra:
        if flag not in merged:
            merged.append(flag)
    if merged:
        target["QTWEBENGINE_CHROMIUM_FLAGS"] = " ".join(merged)
    return target


class BackendRuntime:
    """在本进程后台线程里跑现有 ThreadingHTTPServer。"""

    def __init__(self, controller: Controller, app: App, httpd: ThreadingHTTPServer,
                 port: int, thread: threading.Thread):
        self.controller = controller
        self.app = app
        self.httpd = httpd
        self.port = int(port)
        self.thread = thread
        self._stopped = threading.Event()
        self.url = console_url(self.port)

    def stop(self, reason: str = "窗口已关闭") -> None:
        if self._stopped.is_set():
            return
        self._stopped.set()
        try:
            self.app.request_shutdown(reason)
        except Exception:  # noqa: BLE001
            pass
        try:
            self.controller.shutdown()
        except Exception as e:  # noqa: BLE001
            print(f"[控制台] 释放机械臂/摄像头时出错：{e}", flush=True)
        try:
            self.httpd.shutdown()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.httpd.server_close()
        except Exception:  # noqa: BLE001
            pass
        if self.thread.is_alive():
            self.thread.join(timeout=5)
        print("[控制台] 已退出", flush=True)

    @property
    def stopped(self) -> bool:
        return self._stopped.is_set()


def start_backend(
    *,
    http_port: int | None = None,
    mock_llm: bool = False,
    serial_port: str | None = None,
    robot_id: str = "my_follower",
    max_step: float | None = None,
    no_camera: bool = False,
    camera_device: str | None = None,
    no_return_on_exit: bool = False,
    env: Mapping[str, str] | None = None,
) -> BackendRuntime:
    ensure_user_dirs()
    preferred = resolve_preferred_port(http_port, env=env)
    try:
        port = pick_listen_port(preferred)
    except RuntimeError as e:
        raise DesktopAppError(str(e)) from e
    if port != preferred:
        print(f"[控制台] 端口 {preferred} 占用，改用 {port}", flush=True)

    controller = Controller(
        port=serial_port,
        robot_id=robot_id,
        mock_llm=mock_llm,
        max_step=max_step,
        camera_enabled=False if no_camera else None,
        camera_device_=camera_device,
        return_on_exit=not no_return_on_exit,
    )
    # 窗口生命周期由桌面壳负责，不靠浏览器心跳超时退出。
    app = App(controller, exit_with_window=False)
    try:
        httpd = ThreadingHTTPServer(("127.0.0.1", port), make_handler(app))
    except OSError as e:
        controller.shutdown()
        raise DesktopAppError(f"无法监听 127.0.0.1:{port}：{e}") from e
    httpd.daemon_threads = True
    thread = threading.Thread(target=httpd.serve_forever, name="http", daemon=True)
    thread.start()
    runtime = BackendRuntime(controller, app, httpd, port, thread)
    print(
        f"[控制台] 后端已启动：{runtime.url}  （模拟机械臂模式，LLM: {controller._llm_name()}）",
        flush=True,
    )
    return runtime


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="SO-ARM101 控制台（PySide6 桌面窗口）")
    p.add_argument("--http-port", type=int, default=None,
                   help=f"本地 HTTP 端口（默认环境变量 SOARM_CONSOLE_PORT 或 {DEFAULT_PORT}）")
    p.add_argument("--no-browser", "--headless", dest="no_browser", action="store_true",
                   help="只启动后端，不打开桌面窗口")
    p.add_argument("--mock-llm", action="store_true", help="不调用 LLM，用内置固定计划")
    p.add_argument("--port", default=None, help=f"真机串口（默认 {default_serial_port()}）")
    p.add_argument("--id", default="my_follower", help="校准 id")
    p.add_argument("--max-step", type=float, default=None)
    p.add_argument("--no-camera", action="store_true")
    p.add_argument("--camera-device", default=None)
    p.add_argument("--no-return-on-exit", action="store_true")
    p.add_argument("--ready-timeout", type=float, default=BACKEND_READY_TIMEOUT_S,
                   help="等待 /api/ping 就绪的秒数")
    return p.parse_args(argv)


def _start_from_args(args: argparse.Namespace) -> BackendRuntime:
    return start_backend(
        http_port=args.http_port,
        mock_llm=args.mock_llm,
        serial_port=args.port,
        robot_id=args.id,
        max_step=args.max_step,
        no_camera=args.no_camera,
        camera_device=args.camera_device,
        no_return_on_exit=args.no_return_on_exit,
    )


def _install_signal_handlers(on_signal) -> None:
    def handler(signum, _frame):
        on_signal(signum)

    signal.signal(signal.SIGINT, handler)
    signal.signal(signal.SIGTERM, handler)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, handler)


def run_headless(args: argparse.Namespace) -> int:
    runtime = None
    try:
        runtime = _start_from_args(args)
        wait_for_backend(runtime.port, timeout_s=args.ready_timeout)
    except DesktopAppError as e:
        print(f"[控制台] {e}", flush=True)
        if runtime is not None:
            runtime.stop("后端启动失败")
        return 3

    stop_reason = {"text": None}

    def on_signal(signum):
        stop_reason["text"] = f"收到信号 {signum}"
        runtime.app.request_shutdown(stop_reason["text"])

    _install_signal_handlers(on_signal)
    try:
        while not runtime.app.shutdown_requested.wait(0.5):
            pass
    except KeyboardInterrupt:
        runtime.app.request_shutdown("键盘中断")
    finally:
        runtime.stop(stop_reason["text"] or runtime.app.shutdown_reason or "后端退出")
    return 0


def _show_error_dialog(title: str, text: str) -> None:
    try:
        from PySide6.QtWidgets import QApplication, QMessageBox
    except Exception:  # noqa: BLE001
        print(f"[控制台] {title}：{text}", flush=True)
        return
    app = QApplication.instance()
    owns = False
    if app is None:
        app = QApplication(sys.argv[:1])
        owns = True
    QMessageBox.critical(None, title, text)
    if owns:
        app.quit()


def _import_qt():
    try:
        from PySide6.QtCore import QTimer, QUrl
        from PySide6.QtGui import QDesktopServices, QIcon
        from PySide6.QtWidgets import (
            QApplication,
            QFileDialog,
            QInputDialog,
            QMainWindow,
            QMessageBox,
        )
        from PySide6.QtWebEngineCore import (
            QWebEnginePage,
            QWebEngineProfile,
            QWebEngineSettings,
        )
        from PySide6.QtWebEngineWidgets import QWebEngineView
    except Exception as e:  # noqa: BLE001
        raise DesktopAppError(
            "无法加载 PySide6 / QtWebEngineWidgets。请先执行：pip install -r requirements.txt\n"
            f"详细错误：{e}"
        ) from e
    return {
        "QTimer": QTimer,
        "QUrl": QUrl,
        "QDesktopServices": QDesktopServices,
        "QIcon": QIcon,
        "QApplication": QApplication,
        "QFileDialog": QFileDialog,
        "QInputDialog": QInputDialog,
        "QMainWindow": QMainWindow,
        "QMessageBox": QMessageBox,
        "QWebEnginePage": QWebEnginePage,
        "QWebEngineProfile": QWebEngineProfile,
        "QWebEngineSettings": QWebEngineSettings,
        "QWebEngineView": QWebEngineView,
    }


def _dialog_parent(page):
    parent = page.parent()
    while parent is not None and not hasattr(parent, "windowTitle"):
        parent = parent.parent() if hasattr(parent, "parent") else None
    return parent


def create_console_page(qt: dict, profile, parent=None):
    QWebEnginePage = qt["QWebEnginePage"]
    QDesktopServices = qt["QDesktopServices"]
    QUrl = qt["QUrl"]
    QMessageBox = qt["QMessageBox"]
    QInputDialog = qt["QInputDialog"]
    QFileDialog = qt["QFileDialog"]

    class ConsolePage(QWebEnginePage):
        def acceptNavigationRequest(self, url, nav_type, is_main_frame):  # noqa: N802
            href = url.toString() if hasattr(url, "toString") else str(url)
            if is_main_frame and should_open_externally(href):
                QDesktopServices.openUrl(QUrl(href))
                return False
            return super().acceptNavigationRequest(url, nav_type, is_main_frame)

        def createWindow(self, _type):  # noqa: N802
            # 返回临时页以拿到目标 URL；真正打开时再分流。
            popup = ConsolePage(self.profile(), self)

            def _route(qurl, page=popup):
                href = qurl.toString()
                if should_open_externally(href):
                    QDesktopServices.openUrl(qurl)
                elif href and href != "about:blank":
                    self.setUrl(qurl)
                page.deleteLater()

            popup.urlChanged.connect(_route)
            return popup

        def javaScriptAlert(self, _origin, msg):  # noqa: N802
            QMessageBox.information(_dialog_parent(self), WINDOW_TITLE, str(msg))

        def javaScriptConfirm(self, _origin, msg):  # noqa: N802
            btn = QMessageBox.question(
                _dialog_parent(self),
                WINDOW_TITLE,
                str(msg),
                QMessageBox.StandardButton.Ok | QMessageBox.StandardButton.Cancel,
                QMessageBox.StandardButton.Ok,
            )
            return btn == QMessageBox.StandardButton.Ok

        def javaScriptPrompt(self, _origin, msg, default_value):  # noqa: N802
            text, ok = QInputDialog.getText(
                _dialog_parent(self), WINDOW_TITLE, str(msg), text=str(default_value or "")
            )
            return bool(ok), str(text if ok else "")

        def chooseFiles(self, mode, old_files, accepted_mime_types):  # noqa: N802
            parent_w = _dialog_parent(self)
            start = old_files[0] if old_files else ""
            filters = ";;".join(accepted_mime_types) if accepted_mime_types else ""
            Mode = QWebEnginePage.FileSelectionMode
            if mode == Mode.FileSelectOpenMultiple:
                files, _ = QFileDialog.getOpenFileNames(parent_w, "选择文件", start, filters)
                return list(files)
            if mode == Mode.FileSelectUploadFolder:
                folder = QFileDialog.getExistingDirectory(parent_w, "选择文件夹", start)
                return [folder] if folder else []
            if mode == Mode.FileSelectSave:
                path, _ = QFileDialog.getSaveFileName(parent_w, "保存文件", start, filters)
                return [path] if path else []
            path, _ = QFileDialog.getOpenFileName(parent_w, "选择文件", start, filters)
            return [path] if path else []

    page = ConsolePage(profile, parent)
    page.newWindowRequested.connect(lambda req, p=page: _handle_new_window(qt, p, req))
    return page


def _handle_new_window(qt: dict, page, request) -> None:
    url = request.requestedUrl()
    href = url.toString()
    if should_open_externally(href):
        qt["QDesktopServices"].openUrl(url)
        return
    page.setUrl(url)


def _on_download_requested(qt: dict, parent, download) -> None:
    QFileDialog = qt["QFileDialog"]
    suggested_dir = download.downloadDirectory() or str(Path.home())
    suggested_name = download.downloadFileName() or "download"
    path, _ = QFileDialog.getSaveFileName(
        parent, "保存文件", str(Path(suggested_dir) / suggested_name)
    )
    if not path:
        download.cancel()
        return
    target = Path(path)
    download.setDownloadDirectory(str(target.parent))
    download.setDownloadFileName(target.name)
    download.accept()


def _apply_web_settings(qt: dict, settings) -> None:
    Attr = qt["QWebEngineSettings"].WebAttribute
    settings.setAttribute(Attr.JavascriptEnabled, True)
    settings.setAttribute(Attr.JavascriptCanOpenWindows, True)
    settings.setAttribute(Attr.LocalStorageEnabled, True)
    settings.setAttribute(Attr.LocalContentCanAccessFileUrls, True)
    settings.setAttribute(Attr.LocalContentCanAccessRemoteUrls, True)
    settings.setAttribute(Attr.PlaybackRequiresUserGesture, False)
    settings.setAttribute(Attr.ErrorPageEnabled, True)
    settings.setAttribute(Attr.FullScreenSupportEnabled, True)
    settings.setAttribute(Attr.AllowRunningInsecureContent, False)


def create_main_window(qt: dict, runtime: BackendRuntime):
    QMainWindow = qt["QMainWindow"]
    QWebEngineView = qt["QWebEngineView"]
    QWebEngineProfile = qt["QWebEngineProfile"]
    QIcon = qt["QIcon"]
    QUrl = qt["QUrl"]
    QTimer = qt["QTimer"]

    class ConsoleWindow(QMainWindow):
        def __init__(self):
            super().__init__()
            self.runtime = runtime
            self._closing = False
            self.setWindowTitle(WINDOW_TITLE)
            self.resize(DEFAULT_WIDTH, DEFAULT_HEIGHT)
            self.setMinimumSize(MIN_WIDTH, MIN_HEIGHT)
            icon_path = find_icon_path()
            if icon_path is not None:
                icon = QIcon(str(icon_path))
                self.setWindowIcon(icon)

            # 使用默认 profile，避免窗口销毁时 named profile 先于 page 释放。
            self.profile = QWebEngineProfile.defaultProfile()
            self.profile.downloadRequested.connect(
                lambda item: _on_download_requested(qt, self, item)
            )
            _apply_web_settings(qt, self.profile.settings())

            self.view = QWebEngineView(self)
            self.page = create_console_page(qt, self.profile, self.view)
            _apply_web_settings(qt, self.page.settings())
            self.view.setPage(self.page)
            self.setCentralWidget(self.view)
            self.view.setUrl(QUrl(runtime.url))

            self._watch = QTimer(self)
            self._watch.setInterval(250)
            self._watch.timeout.connect(self._poll_backend)
            self._watch.start()

        def _poll_backend(self):
            if self.runtime.app.shutdown_requested.is_set() and not self._closing:
                self.close()

        def closeEvent(self, event):  # noqa: N802
            if not self._closing:
                self._closing = True
                self._watch.stop()
                try:
                    self.view.stop()
                    self.view.setPage(qt["QWebEnginePage"](self.profile, self.view))
                    self.page.deleteLater()
                except Exception:  # noqa: BLE001
                    pass
                self.runtime.stop("窗口已关闭")
            event.accept()

    window = ConsoleWindow()
    icon_path = find_icon_path()
    if icon_path is not None:
        window.setWindowIcon(QIcon(str(icon_path)))
    return window


def run_gui(args: argparse.Namespace) -> int:
    configure_webengine_environment()
    try:
        qt = _import_qt()
    except DesktopAppError as e:
        print(f"[控制台] {e}", flush=True)
        return 2

    QApplication = qt["QApplication"]
    qt_app = QApplication.instance() or QApplication(sys.argv[:1])
    qt_app.setApplicationName(WINDOW_TITLE)
    qt_app.setOrganizationName("SO-ARM101")
    icon_path = find_icon_path()
    if icon_path is not None:
        qt_app.setWindowIcon(qt["QIcon"](str(icon_path)))

    runtime = None
    try:
        runtime = _start_from_args(args)
        wait_for_backend(runtime.port, timeout_s=args.ready_timeout)
    except DesktopAppError as e:
        if runtime is not None:
            runtime.stop("后端启动失败")
        _show_error_dialog("无法启动控制台", str(e))
        return 3
    except Exception as e:  # noqa: BLE001
        if runtime is not None:
            runtime.stop("后端启动失败")
        _show_error_dialog("无法启动控制台", f"后端启动失败：{e}")
        return 3

    window = create_main_window(qt, runtime)
    window.show()

    def on_signal(signum):
        runtime.app.request_shutdown(f"收到信号 {signum}")
        qt["QTimer"].singleShot(0, window.close)

    _install_signal_handlers(on_signal)
    # 让 Python 信号在 Qt 事件循环里有机会被处理。
    pulse = qt["QTimer"]()
    pulse.timeout.connect(lambda: None)
    pulse.start(200)

    rc = qt_app.exec()
    if not runtime.stopped:
        runtime.stop("应用退出")
    return int(rc or 0)


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.no_browser:
        return run_headless(args)
    return run_gui(args)


if __name__ == "__main__":
    sys.exit(main())
