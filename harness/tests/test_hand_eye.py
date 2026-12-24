"""九点手眼标定、move_to_pixel / move_to_xyz 的离线测试。"""
from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from harness.config import HarnessConfig
from harness.hand_eye import (
    bundled_calibration_path,
    get_calibration,
    jpeg_size,
    load_calibration_file,
    parse_calibration,
    parse_calibration_text,
    reload_calibration,
)
from harness.kinematics import get_kinematics, kinematics_error
from harness.protocol import build_request, build_system_prompt
from harness.robot import MockRobot
from harness.validator import ValidationError, validate_plan

KIN = get_kinematics()
REASON = kinematics_error() or "URDF / 运动学不可用"

IMAGE_POINTS = [
    (353.036438, 318.956451),
    (295.346863, 318.204163),
    (237.347427, 317.857452),
    (353.28418, 232.057358),
    (296.263275, 231.605667),
    (239.093658, 230.683441),
    (353.683838, 147.158951),
    (297.213104, 146.595306),
    (240.612396, 145.638489),
]
PLATFORM_POINTS = [
    (121.5, 2.1),
    (181.9, -2.2),
    (238.9, -5.8),
    (142.0, -70.1),
    (196.5, -88.5),
    (237.1, -83.8),
    (132.4, -127.5),
    (189.7, -169.0),
    (242.6, -172.7),
]
HOMOGRAPHY = [
    [-1.06708879, -0.116734076, 623.116071],
    [0.122419345, 1.37944409, -477.522382],
    [0.00188839504, -0.000179226514, 1.0],
]


def _calib_dict():
    return {
        "frame_width": 640,
        "frame_height": 480,
        "reprojection_error_mm": 9.70780453,
        "unit": "mm",
        "mapping": "image_to_platform",
        "homography": HOMOGRAPHY,
        "image_points": [list(p) for p in IMAGE_POINTS],
        "platform_points": [list(p) for p in PLATFORM_POINTS],
    }


def _calib_text():
    rows = "\n".join(" ".join(str(v) for v in row) for row in HOMOGRAPHY)
    return (
        "mapping: image_to_platform\n"
        "unit: mm\n"
        "frame_width: 640\n"
        "frame_height: 480\n"
        "reprojection_error_mm: 9.70780453\n"
        "homography:\n"
        f"{rows}\n"
    )


class HandEyeMappingTests(unittest.TestCase):
    def setUp(self):
        self.cal = load_calibration_file(bundled_calibration_path())

    def test_nine_points_rms_matches_recorded(self):
        errs = []
        for (u, v), (x, y) in zip(IMAGE_POINTS, PLATFORM_POINTS):
            px, py = self.cal.pixel_to_platform(u, v)
            errs.append((px - x) ** 2 + (py - y) ** 2)
        rms = math.sqrt(sum(errs) / len(errs))
        self.assertAlmostEqual(rms, 9.71, delta=0.02)
        self.assertAlmostEqual(self.cal.rms_mm(), 9.71, delta=0.02)

    def test_mm_to_cm(self):
        u, v = IMAGE_POINTS[4]
        x_mm, y_mm = self.cal.pixel_to_platform(u, v)
        x_cm, y_cm = self.cal.pixel_to_xy_cm(u, v)
        self.assertAlmostEqual(x_cm, x_mm / 10.0, places=9)
        self.assertAlmostEqual(y_cm, y_mm / 10.0, places=9)

    def test_resolution_scaling(self):
        u, v = IMAGE_POINTS[1]
        base = self.cal.pixel_to_xy_cm(u, v)
        scaled = self.cal.pixel_to_xy_cm(u * 2, v * 2, (1280, 960))
        self.assertAlmostEqual(scaled[0], base[0], places=6)
        self.assertAlmostEqual(scaled[1], base[1], places=6)
        # 同一像素在未缩放时应对应不同桌面点
        unscaled = self.cal.pixel_to_xy_cm(u * 2, v * 2)
        self.assertGreater(abs(unscaled[0] - base[0]) + abs(unscaled[1] - base[1]), 0.5)

    def test_parse_json_and_text(self):
        a = parse_calibration(_calib_dict())
        b = parse_calibration_text(json.dumps(_calib_dict()))
        c = parse_calibration_text(_calib_text())
        wrapped = parse_calibration_text("结果如下：\n" + json.dumps({"image_to_platform": _calib_dict()}))
        u, v = IMAGE_POINTS[0]
        want = a.pixel_to_xy_cm(u, v)
        for cal in (b, c, wrapped):
            got = cal.pixel_to_xy_cm(u, v)
            self.assertAlmostEqual(got[0], want[0], places=6)
            self.assertAlmostEqual(got[1], want[1], places=6)
            self.assertEqual(cal.frame_width, 640)
            self.assertEqual(cal.frame_height, 480)

    def test_parse_rejects_empty(self):
        with self.assertRaises(Exception):
            parse_calibration_text("没有矩阵")

    def test_jpeg_size_reads_sof(self):
        # 最小 SOF0 段：宽 640 高 480
        jpeg = bytes([
            0xFF, 0xD8, 0xFF, 0xC0, 0x00, 0x11, 0x08,
            0x01, 0xE0, 0x02, 0x80, 0x03, 0x01, 0x22, 0x00, 0x02, 0x11, 0x01, 0x03, 0x11, 0x01,
            0xFF, 0xD9,
        ])
        self.assertEqual(jpeg_size(jpeg), (640, 480))


class HandEyeRequestTests(unittest.TestCase):
    def test_request_contains_fk_and_calibration(self):
        cfg = HarnessConfig.build(use_calibration=False)
        r = MockRobot(cfg)
        r.connect()
        req = build_request("去拿积木", r.get_state(), r.start_pose, cfg, image_b64=None,
                            image_size=(640, 480))
        self.assertIn("ee_position_cm", req)
        self.assertIsNotNone(req["ee_position_cm"])
        self.assertEqual(len(req["ee_position_cm"]), 3)
        self.assertTrue(req["hand_eye"]["calibrated"])
        self.assertEqual(req["image_size"], {"width": 640, "height": 480})
        prompt = build_system_prompt(req)
        self.assertIn("move_to_pixel", prompt)
        self.assertIn("640×480", prompt)
        types = {a["type"] for a in req["available_actions"]}
        self.assertIn("move_to_pixel", types)
        self.assertIn("move_to_xyz", types)
        self.assertIn("move_ee", types)
        self.assertIn("move_ee_to", types)


@unittest.skipIf(KIN is None, REASON)
class HandEyeActionTests(unittest.TestCase):
    def setUp(self):
        self.cfg = HarnessConfig.build(use_calibration=False)
        self.r = MockRobot(self.cfg)
        self.r.connect()
        reload_calibration()

    def test_validator_rejects_bad_pixel_and_low_z(self):
        s = self.r.get_state()
        with self.assertRaises(ValidationError):
            validate_plan({"actions": [{"type": "move_to_pixel", "u": "x", "v": 10}]},
                          self.cfg, s, self.r.start_pose)
        with self.assertRaises(ValidationError):
            validate_plan({"actions": [{"type": "move_to_pixel", "u": 5000, "v": 10}]},
                          self.cfg, s, self.r.start_pose)
        with self.assertRaises(ValidationError):
            validate_plan({"actions": [{"type": "move_to_xyz", "x_cm": 18, "y_cm": 0, "z_cm": 0.2}]},
                          self.cfg, s, self.r.start_pose)
        with self.assertRaises(ValidationError):
            validate_plan({"actions": [{"type": "move_to_xyz", "x_cm": 18, "y_cm": 0}]},
                          self.cfg, s, self.r.start_pose)

    def test_legacy_actions_still_accepted(self):
        s = self.r.get_state()
        plan = validate_plan({"actions": [
            {"type": "move_ee", "direction": "up", "distance_cm": 3, "duration_s": 2},
            {"type": "gripper", "value": 40, "duration_s": 1},
        ]}, self.cfg, s, self.r.start_pose)
        self.assertEqual(plan.actions[0]["type"], "move_ee")
        self.assertEqual(plan.actions[1]["type"], "gripper")

    def test_move_to_xyz_mock_execute(self):
        kin = get_kinematics()
        s = self.r.get_state()
        x, y, z = kin.forward(s)
        target = [round(x - 2.0, 2), round(y, 2), round(max(z, 5.0), 2)]
        plan = validate_plan({"actions": [{
            "type": "move_to_xyz", "x_cm": target[0], "y_cm": target[1], "z_cm": target[2],
        }]}, self.cfg, s, self.r.start_pose)
        a = plan.actions[0]
        self.assertEqual(a["type"], "move_to_xyz")
        self.r.execute_action(a)
        end = kin.forward(self.r.get_state())
        dist = math.sqrt(sum((end[i] - target[i]) ** 2 for i in range(3)))
        self.assertLess(dist, 0.6)

    def test_move_to_pixel_mock_execute(self):
        kin = get_kinematics()
        cal = get_calibration()
        self.assertIsNotNone(cal)
        s = self.r.get_state()
        u, v = 296.263275, 231.605667
        x_cm, y_cm = cal.pixel_to_xy_cm(u, v)
        z_cm = 5.0
        plan = validate_plan({"actions": [{
            "type": "move_to_pixel", "u": u, "v": v, "z_cm": z_cm, "approach_z_cm": 8.0,
        }]}, self.cfg, s, self.r.start_pose, image_size=(640, 480))
        a = plan.actions[0]
        self.assertEqual(a["type"], "move_to_pixel")
        self.assertAlmostEqual(a["x_cm"], round(x_cm, 2), places=2)
        self.assertAlmostEqual(a["y_cm"], round(y_cm, 2), places=2)
        self.r.execute_action(a)
        end = kin.forward(self.r.get_state())
        self.assertLess(abs(end[0] - x_cm), 0.6)
        self.assertLess(abs(end[1] - y_cm), 0.6)
        self.assertLess(abs(end[2] - z_cm), 0.6)

    def test_move_to_pixel_scales_live_frame(self):
        cal = get_calibration()
        s = self.r.get_state()
        u, v = 296.263275, 231.605667
        plan = validate_plan({"actions": [{
            "type": "move_to_pixel", "u": u * 2, "v": v * 2, "z_cm": 5.0, "approach_z_cm": 8.0,
        }]}, self.cfg, s, self.r.start_pose, image_size=(1280, 960))
        x_cm, y_cm = cal.pixel_to_xy_cm(u, v)
        self.assertAlmostEqual(plan.actions[0]["x_cm"], round(x_cm, 2), places=2)
        self.assertAlmostEqual(plan.actions[0]["y_cm"], round(y_cm, 2), places=2)


class HandEyePersistTests(unittest.TestCase):
    def test_import_writes_user_file(self):
        from harness.hand_eye import import_calibration, user_calibration_path
        with tempfile.TemporaryDirectory() as tmp:
            user = Path(tmp) / "hand_eye.json"
            with patch("harness.hand_eye.user_calibration_path", return_value=user):
                cal = import_calibration(_calib_text())
                self.assertTrue(user.is_file())
                self.assertEqual(cal.frame_width, 640)
                loaded = json.loads(user.read_text(encoding="utf-8"))
                self.assertEqual(loaded["frame_width"], 640)
                self.assertEqual(len(loaded["homography"]), 3)
            reload_calibration()
        # 确认默认路径函数仍指向配置目录文件名
        self.assertEqual(user_calibration_path().name, "hand_eye.json")


if __name__ == "__main__":
    unittest.main()
