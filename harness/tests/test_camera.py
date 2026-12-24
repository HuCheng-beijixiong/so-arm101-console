"""摄像头枚举、设备解析、切换与 .env 持久化（不依赖真实摄像头）。"""
from __future__ import annotations

import json
import os
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch

from harness.camera import (
    CameraError,
    _caps_are_capture,
    _to_index,
    cameras_payload,
    devices_match,
    list_cameras,
    match_listed_camera,
    opencv_source,
    persist_camera_settings,
    pretty_camera_name,
)
from harness.webui.controller import ApiError, Controller
from harness.webui.server import App, make_handler


USB_BY_ID = "usb-2MP_USB_Camera_2MP_USB_Camera_04434000_P120800_SN0002-video-index0"
INTEGRATED_BY_ID = "usb-Integrated_Camera_Integrated_C_0001-video-index0"


def _write_sysfs_node(root: Path, name: str, device_name: str, index: str) -> None:
    node = root / name
    node.mkdir(parents=True)
    (node / "name").write_text(device_name + "\n", encoding="utf-8")
    (node / "index").write_text(index + "\n", encoding="utf-8")


class CameraEnumerateTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.base = Path(self.tmp.name)
        self.sysfs = self.base / "sys"
        self.by_id = self.base / "by-id"
        self.dev = self.base / "dev"
        self.sysfs.mkdir()
        self.by_id.mkdir()
        self.dev.mkdir()
        _write_sysfs_node(self.sysfs, "video0", "Integrated Camera: Integrated C", "0")
        _write_sysfs_node(self.sysfs, "video1", "Integrated Camera: Integrated C", "1")
        _write_sysfs_node(self.sysfs, "video2", "2MP USB Camera: 2MP USB Camera", "0")
        _write_sysfs_node(self.sysfs, "video3", "2MP USB Camera: 2MP USB Camera", "1")
        (self.dev / "video0").write_bytes(b"")
        (self.dev / "video1").write_bytes(b"")
        (self.dev / "video2").write_bytes(b"")
        (self.dev / "video3").write_bytes(b"")
        (self.by_id / INTEGRATED_BY_ID).symlink_to(self.dev / "video0")
        (self.by_id / USB_BY_ID).symlink_to(self.dev / "video2")
        (self.by_id / "usb-Integrated_Camera_Integrated_C_0001-video-index1").symlink_to(self.dev / "video1")
        (self.by_id / "usb-2MP_USB_Camera_2MP_USB_Camera_04434000_P120800_SN0002-video-index1").symlink_to(
            self.dev / "video3")

    def tearDown(self):
        self.tmp.cleanup()

    def test_pretty_name(self):
        self.assertEqual(pretty_camera_name("2MP USB Camera: 2MP USB Camera"), "2MP USB Camera")
        self.assertEqual(pretty_camera_name("Integrated Camera: Integrated C"), "Integrated Camera")

    def test_linux_sysfs_filters_metadata_nodes(self):
        cams = list_cameras(sysfs_root=self.sysfs, by_id_dir=self.by_id, dev_root=self.dev)
        paths = [c["path"] for c in cams]
        self.assertEqual(paths, [str(self.dev / "video0"), str(self.dev / "video2")])
        labels = [c["label"] for c in cams]
        self.assertIn(f"Integrated Camera ({self.dev / 'video0'})", labels)
        self.assertIn(f"2MP USB Camera ({self.dev / 'video2'})", labels)
        usb = next(c for c in cams if c["index"] == 2)
        self.assertTrue(usb["id"].endswith(USB_BY_ID))
        self.assertEqual(usb["name"], "2MP USB Camera")
        ids = [c["id"] for c in cams]
        self.assertFalse(any("video-index1" in i for i in ids))

    def test_querycap_metadata_bits(self):
        # VIDEO_CAPTURE | DEVICE_CAPS
        self.assertTrue(_caps_are_capture(0x84200001, 0x04200001))
        # META_CAPTURE only
        self.assertFalse(_caps_are_capture(0x84A00000, 0x00A00000))

    def test_missing_sysfs_falls_back_without_crash(self):
        missing = self.base / "no-sysfs"
        with patch("harness.camera._probe_index_cameras", return_value=[]):
            cams = list_cameras(sysfs_root=missing, by_id_dir=self.by_id, dev_root=self.dev)
        self.assertEqual(cams, [])

    def test_list_cameras_never_raises(self):
        with patch("harness.camera._linux_sysfs_cameras", side_effect=RuntimeError("boom")):
            self.assertEqual(list_cameras(), [])


class CameraResolveTests(unittest.TestCase):
    def test_index_and_dev_video(self):
        self.assertEqual(_to_index(2), 2)
        self.assertEqual(_to_index("2"), 2)
        self.assertEqual(_to_index("/dev/video2"), 2)
        self.assertEqual(opencv_source("/dev/video2"), 2)

    def test_by_id_symlink_resolves(self):
        with tempfile.TemporaryDirectory() as d:
            base = Path(d)
            target = base / "video2"
            target.write_bytes(b"")
            link = base / USB_BY_ID
            link.symlink_to(target)
            self.assertEqual(_to_index(str(link)), 2)
            self.assertEqual(opencv_source(str(link)), 2)
            self.assertTrue(devices_match(str(link), "2"))

    def test_unknown_device_rejected(self):
        with self.assertRaises(CameraError):
            _to_index("COM3")

    def test_match_listed_camera(self):
        cams = [{
            "id": f"/dev/v4l/by-id/{USB_BY_ID}",
            "path": "/dev/video2",
            "index": 2,
            "by_id": f"/dev/v4l/by-id/{USB_BY_ID}",
            "label": "2MP USB Camera (/dev/video2)",
        }]
        self.assertEqual(match_listed_camera("2", cams)["index"], 2)
        self.assertEqual(match_listed_camera("/dev/video2", cams)["index"], 2)
        self.assertEqual(match_listed_camera(f"/dev/v4l/by-id/{USB_BY_ID}", cams)["index"], 2)


class CameraPersistAndApiTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.env_file = Path(self.tmp.name) / ".env"
        self.env_file.write_text(
            "# keep me\nLLM_MODEL=grok-4\nCAMERA_ENABLED=0\nCAMERA_DEVICE=0\n",
            encoding="utf-8",
        )
        self._old_env = {k: os.environ.get(k) for k in ("CAMERA_DEVICE", "CAMERA_ENABLED")}
        os.environ.pop("CAMERA_DEVICE", None)
        os.environ.pop("CAMERA_ENABLED", None)
        self.env_patch = patch("harness.api_settings.env_path", return_value=self.env_file)
        self.path_patch = patch("harness.paths.env_path", return_value=self.env_file)
        self.env_patch.start()
        self.path_patch.start()
        self.cams = [
            {
                "id": f"/dev/v4l/by-id/{INTEGRATED_BY_ID}",
                "path": "/dev/video0",
                "index": 0,
                "name": "Integrated Camera",
                "raw_name": "Integrated Camera: Integrated C",
                "by_id": f"/dev/v4l/by-id/{INTEGRATED_BY_ID}",
                "label": "Integrated Camera (/dev/video0)",
            },
            {
                "id": f"/dev/v4l/by-id/{USB_BY_ID}",
                "path": "/dev/video2",
                "index": 2,
                "name": "2MP USB Camera",
                "raw_name": "2MP USB Camera: 2MP USB Camera",
                "by_id": f"/dev/v4l/by-id/{USB_BY_ID}",
                "label": "2MP USB Camera (/dev/video2)",
            },
        ]
        self.list_patch = patch("harness.camera.list_cameras", return_value=self.cams)
        self.list_patch.start()
        self.ctrl = Controller(mock_llm=True, camera_enabled=False, camera_device_="/dev/video0",
                               realtime_mock=False)

    def tearDown(self):
        try:
            self.ctrl.shutdown()
        except Exception:
            pass
        self.list_patch.stop()
        self.path_patch.stop()
        self.env_patch.stop()
        for k, v in self._old_env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        self.tmp.cleanup()

    def test_persist_updates_existing_env_and_keeps_other_keys(self):
        persist_camera_settings(device="/dev/video2", enabled=True)
        text = self.env_file.read_text(encoding="utf-8")
        self.assertIn("# keep me", text)
        self.assertIn("LLM_MODEL=grok-4", text)
        self.assertIn("CAMERA_DEVICE=/dev/video2", text)
        self.assertIn("CAMERA_ENABLED=1", text)
        self.assertEqual(os.environ.get("CAMERA_DEVICE"), "/dev/video2")
        self.assertEqual(os.environ.get("CAMERA_ENABLED"), "1")

    def test_select_camera_switches_stream_and_persists(self):
        self.ctrl.select_camera("/dev/video2")
        self.assertEqual(self.ctrl.camera.device, "/dev/video2")
        text = self.env_file.read_text(encoding="utf-8")
        self.assertIn("CAMERA_DEVICE=/dev/video2", text)
        payload = self.ctrl.list_cameras()
        self.assertEqual(payload["device"], "/dev/video2")
        self.assertEqual(payload["selected"], f"/dev/v4l/by-id/{USB_BY_ID}")

    def test_select_camera_rejects_empty(self):
        with self.assertRaises(ApiError):
            self.ctrl.select_camera("")

    def test_toggle_persists_camera_enabled(self):
        self.ctrl.set_camera(True)
        self.assertTrue(self.ctrl.camera_enabled)
        self.assertIn("CAMERA_ENABLED=1", self.env_file.read_text(encoding="utf-8"))
        self.ctrl.set_camera(False)
        self.assertFalse(self.ctrl.camera_enabled)
        self.assertIn("CAMERA_ENABLED=0", self.env_file.read_text(encoding="utf-8"))

    def test_http_list_and_switch(self):
        app = App(self.ctrl, exit_with_window=False)
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(app))
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        port = httpd.server_address[1]
        try:
            listed = _http_json(f"http://127.0.0.1:{port}/api/cameras")
            self.assertTrue(listed["ok"])
            self.assertEqual(len(listed["cameras"]), 2)
            self.assertEqual(listed["cameras"][1]["label"], "2MP USB Camera (/dev/video2)")

            switched = _http_json(
                f"http://127.0.0.1:{port}/api/camera",
                {"device": f"/dev/v4l/by-id/{USB_BY_ID}"},
            )
            self.assertTrue(switched["ok"])
            self.assertEqual(self.ctrl.camera.device, f"/dev/v4l/by-id/{USB_BY_ID}")
            self.assertIn(f"CAMERA_DEVICE=/dev/v4l/by-id/{USB_BY_ID}",
                          self.env_file.read_text(encoding="utf-8"))

            enabled = _http_json(f"http://127.0.0.1:{port}/api/camera", {"enabled": False})
            self.assertTrue(enabled["ok"])
            self.assertFalse(self.ctrl.camera_enabled)
        finally:
            httpd.shutdown()
            httpd.server_close()

    def test_http_rejects_nonlocal_host(self):
        app = App(self.ctrl, exit_with_window=False)
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(app))
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        port = httpd.server_address[1]
        try:
            req = urllib.request.Request(f"http://127.0.0.1:{port}/api/cameras")
            req.add_header("Host", "evil.example")
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(req, timeout=5)
            self.assertEqual(ctx.exception.code, 403)
        finally:
            httpd.shutdown()
            httpd.server_close()


def _http_json(url: str, body: dict | None = None) -> dict:
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method="GET" if body is None else "POST")
    if body is not None:
        req.add_header("Content-Type", "application/json")
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read().decode())


class CameraPayloadTests(unittest.TestCase):
    def test_payload_matches_numeric_device(self):
        cams = [{
            "id": "/dev/video0",
            "path": "/dev/video0",
            "index": 0,
            "name": "Integrated Camera",
            "by_id": None,
            "label": "Integrated Camera (/dev/video0)",
        }]
        with patch("harness.camera.list_cameras", return_value=cams), \
             patch("harness.camera.camera_device", return_value="0"):
            payload = cameras_payload()
        self.assertEqual(payload["selected"], "/dev/video0")
        self.assertEqual(payload["device"], "0")
