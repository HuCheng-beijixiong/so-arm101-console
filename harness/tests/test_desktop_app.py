"""桌面壳辅助逻辑：端口选择、后端就绪、外链分流、关闭生命周期。不需要显示器或真机。"""
from __future__ import annotations

import json
import socket
import threading
import unittest
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import patch

from harness.desktop_app import (
    APP_PING_ID,
    BackendRuntime,
    DesktopAppError,
    configure_webengine_environment,
    console_url,
    find_icon_path,
    pick_listen_port,
    resolve_preferred_port,
    should_open_externally,
    start_backend,
    wait_for_backend,
)
from harness.webui.server import find_free_port, port_in_use


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class _PingHandler(BaseHTTPRequestHandler):
    payload = {"app": APP_PING_ID, "pid": 1}

    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if self.path.split("?", 1)[0] != "/api/ping":
            self.send_error(404)
            return
        body = json.dumps(self.payload).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


class _FakePingServer:
    def __init__(self, payload):
        handler = type("H", (_PingHandler,), {"payload": payload})
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        self.port = int(self.httpd.server_address[1])
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join(timeout=2)


class PortSelectionTests(unittest.TestCase):
    def test_default_port(self):
        self.assertEqual(resolve_preferred_port(None, env={}), 8765)

    def test_env_port(self):
        self.assertEqual(resolve_preferred_port(None, env={"SOARM_CONSOLE_PORT": "9001"}), 9001)

    def test_cli_overrides_env(self):
        self.assertEqual(
            resolve_preferred_port(8777, env={"SOARM_CONSOLE_PORT": "9001"}),
            8777,
        )

    def test_invalid_env_port(self):
        with self.assertRaises(DesktopAppError):
            resolve_preferred_port(None, env={"SOARM_CONSOLE_PORT": "abc"})
        with self.assertRaises(DesktopAppError):
            resolve_preferred_port(None, env={"SOARM_CONSOLE_PORT": "70000"})

    def test_pick_skips_occupied_preferred_port(self):
        occupied = _free_port()
        holder = socket.socket()
        holder.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        holder.bind(("127.0.0.1", occupied))
        holder.listen(1)
        try:
            self.assertTrue(port_in_use(occupied))
            chosen = pick_listen_port(occupied)
            self.assertNotEqual(chosen, occupied)
            self.assertGreaterEqual(chosen, occupied)
            self.assertLess(chosen, occupied + 20)
            self.assertFalse(port_in_use(chosen))
        finally:
            holder.close()

    def test_pick_uses_preferred_when_free(self):
        preferred = find_free_port(_free_port())
        self.assertEqual(pick_listen_port(preferred), preferred)


class BackendReadyTests(unittest.TestCase):
    def test_wait_accepts_console_ping(self):
        with _FakePingServer({"app": APP_PING_ID, "pid": 42}) as srv:
            data = wait_for_backend(srv.port, timeout_s=2.0, interval_s=0.05)
        self.assertEqual(data["app"], APP_PING_ID)
        self.assertEqual(data["pid"], 42)

    def test_wait_rejects_wrong_app_until_timeout(self):
        with _FakePingServer({"app": "other-service"}) as srv:
            with self.assertRaises(DesktopAppError) as ctx:
                wait_for_backend(srv.port, timeout_s=0.35, interval_s=0.05)
        self.assertIn("没有就绪", str(ctx.exception))

    def test_wait_times_out_when_nothing_listens(self):
        port = _free_port()
        with self.assertRaises(DesktopAppError):
            wait_for_backend(port, timeout_s=0.3, interval_s=0.05)

    def test_wait_uses_injected_opener(self):
        class _Resp:
            def read(self):
                return json.dumps({"app": APP_PING_ID, "pid": 7}).encode()

            def __enter__(self):
                return self

            def __exit__(self, *exc):
                return False

        calls = []

        def opener(url, timeout=0.6):
            calls.append((url, timeout))
            return _Resp()

        data = wait_for_backend(8765, timeout_s=1.0, opener=opener)
        self.assertEqual(data["pid"], 7)
        self.assertEqual(calls[0][0], "http://127.0.0.1:8765/api/ping")


class ExternalUrlTests(unittest.TestCase):
    def test_localhost_stays_in_console(self):
        for url in (
            "http://127.0.0.1:8765/",
            "http://127.0.0.1:8765/api/status",
            "http://localhost:9000/index.html",
            "https://localhost/",
            "http://[::1]:8765/",
        ):
            self.assertFalse(should_open_externally(url), url)

    def test_remote_http_opens_externally(self):
        for url in (
            "https://example.com/docs",
            "http://github.com/HuCheng-beijixiong/so-arm101-console",
            "https://api.deepseek.com",
        ):
            self.assertTrue(should_open_externally(url), url)

    def test_non_http_schemes_stay_internal(self):
        for url in ("about:blank", "file:///tmp/x", "data:text/plain,hi", "ws://127.0.0.1:8765"):
            self.assertFalse(should_open_externally(url), url)


class ChromiumFlagTests(unittest.TestCase):
    def test_linux_container_gets_sandbox_fallback(self):
        env = {"QTWEBENGINE_CHROMIUM_FLAGS": "--foo"}
        with patch("harness.desktop_app.sys.platform", "linux"), patch(
            "harness.desktop_app._linux_needs_no_sandbox", return_value=True
        ), patch("harness.desktop_app._linux_needs_disable_gpu", return_value=True):
            configure_webengine_environment(env)
        flags = env["QTWEBENGINE_CHROMIUM_FLAGS"].split()
        self.assertIn("--foo", flags)
        self.assertIn("--disable-dev-shm-usage", flags)
        self.assertIn("--no-sandbox", flags)
        self.assertIn("--disable-gpu", flags)
        self.assertEqual(env.get("QTWEBENGINE_DISABLE_SANDBOX"), "1")

    def test_windows_does_not_inject_linux_flags(self):
        env = {}
        with patch("harness.desktop_app.sys.platform", "win32"):
            configure_webengine_environment(env)
        self.assertNotIn("QTWEBENGINE_CHROMIUM_FLAGS", env)


class IconAndUrlTests(unittest.TestCase):
    def test_icon_is_bundled(self):
        path = find_icon_path()
        self.assertIsNotNone(path)
        self.assertTrue(path.is_file())

    def test_console_url(self):
        self.assertEqual(console_url(8765), "http://127.0.0.1:8765")


class ShutdownLifecycleTests(unittest.TestCase):
    def test_start_ready_stop_releases_backend(self):
        preferred = find_free_port(_free_port())
        runtime = start_backend(
            http_port=preferred,
            mock_llm=True,
            no_camera=True,
        )
        try:
            self.assertIsInstance(runtime, BackendRuntime)
            data = wait_for_backend(runtime.port, timeout_s=8.0, interval_s=0.05)
            self.assertEqual(data["app"], APP_PING_ID)
            with urllib.request.urlopen(console_url(runtime.port) + "/api/status", timeout=2) as resp:
                status = json.loads(resp.read().decode())
            self.assertEqual(status["mode"], "mock")
            self.assertFalse(runtime.controller.closing)
        finally:
            runtime.stop("测试结束")

        self.assertTrue(runtime.stopped)
        self.assertTrue(runtime.controller.closing)
        self.assertFalse(runtime.controller.camera._thread and runtime.controller.camera._thread.is_alive())
        runtime.stop("再次关闭应为空操作")
        with self.assertRaises((urllib.error.URLError, TimeoutError, OSError)):
            urllib.request.urlopen(console_url(runtime.port) + "/api/ping", timeout=0.4)

    def test_stop_is_idempotent_without_gui(self):
        preferred = find_free_port(_free_port())
        runtime = start_backend(http_port=preferred, mock_llm=True, no_camera=True)
        wait_for_backend(runtime.port, timeout_s=8.0)
        runtime.stop("第一次")
        runtime.stop("第二次")
        self.assertTrue(runtime.stopped)


if __name__ == "__main__":
    unittest.main()
