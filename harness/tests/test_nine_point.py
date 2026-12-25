"""内置九点标定：选点、单应、接口、热加载与力矩开关。"""
from __future__ import annotations

import json
import math
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch

from harness.hand_eye import get_calibration, reload_calibration, user_calibration_path
from harness.nine_point import (
    detect_circle_grid,
    make_synthetic_circle_grid,
    select_nine_points,
    solve_homography,
)
from harness.webui.controller import ApiError, Controller
from harness.webui.server import App, make_handler


def _http_json(url: str, body: dict | None = None) -> dict:
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method="GET" if body is None else "POST")
    if body is not None:
        req.add_header("Content-Type", "application/json")
    with urllib.request.urlopen(req, timeout=8) as r:
        return json.loads(r.read().decode())


def _http_bytes(url: str) -> tuple[int, bytes, str]:
    req = urllib.request.Request(url)
    with urllib.request.urlopen(req, timeout=8) as r:
        return r.status, r.read(), r.headers.get("Content-Type", "")


class NinePointGridTests(unittest.TestCase):
    def test_select_nine_from_5x7_reading_order(self):
        centers = []
        for r in range(7):
            for c in range(5):
                centers.append([10.0 + c * 20.0, 30.0 + r * 15.0])
        nine = select_nine_points(centers, 5, 7)
        self.assertEqual(len(nine), 9)
        self.assertEqual(nine[0], [10.0, 30.0])
        self.assertEqual(nine[1], [50.0, 30.0])
        self.assertEqual(nine[2], [90.0, 30.0])
        self.assertEqual(nine[4], [50.0, 75.0])
        self.assertEqual(nine[8], [90.0, 120.0])

    def test_select_nine_orients_transposed_grid(self):
        # 点按列优先给出，函数应整理成阅读顺序后再取 3×3
        centers = []
        for c in range(5):
            for r in range(7):
                centers.append([10.0 + c * 20.0, 30.0 + r * 15.0])
        nine = select_nine_points(centers, 7, 5)
        self.assertEqual(nine[0], [10.0, 30.0])
        self.assertEqual(nine[2][0], 90.0)
        self.assertEqual(nine[8], [90.0, 120.0])

    def test_detect_5x7_and_swapped_7x5(self):
        img57 = make_synthetic_circle_grid(5, 7)
        d57 = detect_circle_grid(img57, cols=5, rows=7, try_swap=True)
        self.assertEqual(len(d57["grid_points"]), 35)
        self.assertEqual(len(d57["image_points"]), 9)
        self.assertEqual((d57["cols"], d57["rows"]), (5, 7))
        # 阅读顺序：1 号在左上，3 号在右上，9 号在右下
        p1, p3, p9 = d57["image_points"][0], d57["image_points"][2], d57["image_points"][8]
        self.assertLess(p1[0], p3[0])
        self.assertLess(p1[1], p9[1])

        img75 = make_synthetic_circle_grid(7, 5)
        d75 = detect_circle_grid(img75, cols=5, rows=7, try_swap=True)
        self.assertEqual(len(d75["image_points"]), 9)
        self.assertEqual((d75["cols"], d75["rows"]), (7, 5))
        q1, q3, q9 = d75["image_points"][0], d75["image_points"][2], d75["image_points"][8]
        self.assertLess(q1[0], q3[0])
        self.assertLess(q1[1], q9[1])

    def test_detect_rejects_blank_image(self):
        import numpy as np
        blank = np.full((480, 640, 3), 255, dtype=np.uint8)
        with self.assertRaises(Exception):
            detect_circle_grid(blank, cols=5, rows=7)


class HomographySolveTests(unittest.TestCase):
    def test_exact_affine_rms_near_zero(self):
        image = []
        platform = []
        for r in range(3):
            for c in range(3):
                u, v = 100.0 + c * 40.0, 80.0 + r * 30.0
                image.append([u, v])
                platform.append([u * 1.5 + 10.0, v * 1.5 - 4.0])
        solved = solve_homography(image, platform)
        self.assertLess(solved["rms_mm"], 1e-6)
        self.assertEqual(len(solved["per_point"]), 9)
        self.assertEqual(solved["outliers"], [])
        H = solved["homography"]
        self.assertEqual(len(H), 3)
        self.assertEqual(len(H[0]), 3)

    def test_outlier_is_flagged(self):
        image = [[float(c * 40), float(r * 40)] for r in range(3) for c in range(3)]
        platform = [[p[0] * 2.0, p[1] * 2.0] for p in image]
        platform[4] = [platform[4][0] + 40.0, platform[4][1] - 35.0]
        solved = solve_homography(image, platform)
        self.assertGreater(solved["rms_mm"], 5.0)
        self.assertIn(5, solved["outliers"])
        self.assertTrue(solved["per_point"][4]["outlier"])
        self.assertGreater(solved["per_point"][4]["error_mm"], solved["per_point"][0]["error_mm"])

    def test_rejects_wrong_count(self):
        with self.assertRaises(Exception):
            solve_homography([[0, 0]], [[1, 1]])


class NinePointApiTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.user = Path(self.tmp.name) / "hand_eye.json"
        self.path_patch = patch("harness.hand_eye.user_calibration_path", return_value=self.user)
        self.path_patch.start()
        reload_calibration()
        self.ctrl = Controller(mock_llm=True, camera_enabled=False, camera_device_="0",
                               realtime_mock=False)
        self.ctrl.camera_enabled = True
        self.frame = make_synthetic_circle_grid(5, 7)
        self.ctrl.camera.inject_frame(self.frame)

    def tearDown(self):
        try:
            self.ctrl.shutdown()
        except Exception:
            pass
        self.path_patch.stop()
        self.tmp.cleanup()
        reload_calibration()

    def _fill_platform_from_fk(self):
        fk = self.ctrl.live_fk_mm()
        self.assertTrue(fk["ok"])
        # 用当前 FK 加偏移，保证 9 个平台点不重合
        pts = []
        for i in range(9):
            pts.append([fk["x_mm"] + (i % 3) * 30.0, fk["y_mm"] + (i // 3) * 30.0])
        return pts

    def test_capture_detect_solve_save_hot_reload(self):
        cap = self.ctrl.capture_calibration_frame()
        self.assertTrue(cap["captured"])
        self.assertEqual(cap["width"], 640)
        det = self.ctrl.detect_calibration_grid({"cols": 5, "rows": 7, "try_swap": True})
        self.assertEqual(len(det["image_points"]), 9)
        plat = self._fill_platform_from_fk()
        solved = self.ctrl.solve_calibration({
            "image_points": det["image_points"],
            "platform_points": plat,
        })
        self.assertIn("rms_mm", solved["solve"])
        self.assertEqual(len(solved["solve"]["per_point"]), 9)
        saved = self.ctrl.save_calibration_session({})
        self.assertTrue(saved["saved"])
        self.assertTrue(self.user.is_file())
        payload = json.loads(self.user.read_text(encoding="utf-8"))
        self.assertEqual(payload["unit"], "mm")
        self.assertFalse(payload["undistorted"])
        self.assertEqual(payload["image_size"], [640, 480])
        self.assertIn("homography", payload)
        self.assertIn("reprojection_error", payload)
        self.assertEqual(len(payload["image_points"]), 9)
        self.assertEqual(len(payload["platform_points"]), 9)
        cal = get_calibration()
        self.assertIsNotNone(cal)
        self.assertEqual(cal.frame_width, 640)
        u, v = det["image_points"][4]
        x_mm, y_mm = cal.pixel_to_platform(u, v)
        self.assertTrue(math.isfinite(x_mm) and math.isfinite(y_mm))
        status = self.ctrl.status()
        self.assertTrue(status["hand_eye"]["calibrated"])
        self.assertTrue(status["hand_eye"]["has_user_override"])
        preview = self.ctrl.test_hand_eye({"u": u, "v": v, "width": 640, "height": 480})
        self.assertAlmostEqual(preview["x_mm"], round(x_mm, 2), places=2)

    def test_reset_restores_default(self):
        self.test_capture_detect_solve_save_hot_reload()
        self.assertTrue(self.user.is_file())
        st = self.ctrl.reset_hand_eye()
        self.assertFalse(self.user.is_file())
        self.assertTrue(st["calibrated"])
        self.assertFalse(st["has_user_override"])
        self.assertAlmostEqual(st["reprojection_error_mm"], 9.71, delta=0.05)

    def test_sample_fills_fk_mm(self):
        self.ctrl.capture_calibration_frame()
        out = self.ctrl.capture_calibration_pose({"index": 3})
        fk = self.ctrl.live_fk_mm()
        self.assertEqual(out["platform_points"][2][0], fk["x_mm"])
        self.assertEqual(out["platform_points"][2][1], fk["y_mm"])

    def test_torque_mock_and_blocks_motion(self):
        off = self.ctrl.set_torque(False)
        self.assertFalse(off["torque"]["enabled"])
        self.assertFalse(self.ctrl.robot.torque_enabled)
        with self.assertRaises(ApiError):
            self.ctrl.home()
        on = self.ctrl.set_torque(True)
        self.assertTrue(on["torque"]["enabled"])

    def test_http_endpoints_and_host_check(self):
        app = App(self.ctrl, exit_with_window=False)
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(app))
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        port = httpd.server_address[1]
        base = f"http://127.0.0.1:{port}"
        try:
            cap = _http_json(f"{base}/api/hand_eye/capture", {})
            self.assertTrue(cap["ok"])
            code, jpeg, ctype = _http_bytes(f"{base}/api/hand_eye/capture.jpg?overlay=0")
            self.assertEqual(code, 200)
            self.assertIn("image/jpeg", ctype)
            self.assertGreater(len(jpeg), 100)

            det = _http_json(f"{base}/api/hand_eye/detect", {"cols": 5, "rows": 7})
            self.assertTrue(det["ok"])
            self.assertEqual(len(det["image_points"]), 9)

            fk = _http_json(f"{base}/api/hand_eye/fk")
            self.assertTrue(fk["ok"])
            self.assertIsNotNone(fk["x_mm"])

            sample = _http_json(f"{base}/api/hand_eye/sample", {"index": 1})
            self.assertEqual(sample["captured_index"], 1)

            torque = _http_json(f"{base}/api/hand_eye/torque", {"enabled": False})
            self.assertFalse(torque["torque"]["enabled"])
            torque = _http_json(f"{base}/api/hand_eye/torque", {"enabled": True})
            self.assertTrue(torque["torque"]["enabled"])

            plat = []
            for i, (u, v) in enumerate(det["image_points"]):
                plat.append([120.0 + (i % 3) * 40.0, -20.0 - (i // 3) * 40.0])
            solved = _http_json(f"{base}/api/hand_eye/solve", {
                "image_points": det["image_points"],
                "platform_points": plat,
            })
            self.assertTrue(solved["ok"])
            self.assertIn("rms_mm", solved["solve"])

            saved = _http_json(f"{base}/api/hand_eye/save", {})
            self.assertTrue(saved["saved"])
            status = _http_json(f"{base}/api/status")
            self.assertTrue(status["hand_eye"]["has_user_override"])
            self.assertAlmostEqual(
                status["hand_eye"]["reprojection_error_mm"],
                round(solved["solve"]["rms_mm"], 2),
                delta=0.05,
            )

            reset = _http_json(f"{base}/api/hand_eye/reset", {})
            self.assertTrue(reset["ok"])
            self.assertFalse(reset["has_user_override"])

            req = urllib.request.Request(f"{base}/api/hand_eye/session")
            req.add_header("Host", "evil.example")
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(req, timeout=5)
            self.assertEqual(ctx.exception.code, 403)
        finally:
            httpd.shutdown()
            httpd.server_close()

    def test_capture_requires_camera(self):
        self.ctrl.camera_enabled = False
        with self.assertRaises(ApiError):
            self.ctrl.capture_calibration_frame()


class DefaultPathStillNamedHandEye(unittest.TestCase):
    def test_user_file_name(self):
        self.assertEqual(user_calibration_path().name, "hand_eye.json")


if __name__ == "__main__":
    unittest.main()
