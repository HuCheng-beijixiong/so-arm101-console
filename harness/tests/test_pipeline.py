"""离线测试（不碰真机、不联网）：python -m unittest harness.tests.test_pipeline -v"""
import io
import json
import unittest
from contextlib import redirect_stdout

from harness import main as hmain
from harness.config import JOINTS, HarnessConfig
from harness.mock_llm import MockLLM
from harness.protocol import SYSTEM_PROMPT, build_request
from harness.robot import MockRobot
from harness.validator import ValidationError, extract_json, validate_plan


def setup():
    cfg = HarnessConfig.build(use_calibration=False)
    r = MockRobot(cfg)
    r.connect()
    return cfg, r


class T(unittest.TestCase):
    def test_extract_json(self):
        self.assertEqual(extract_json('```json\n{"a":1}\n```'), {"a": 1})
        self.assertEqual(extract_json('好的 {"a": {"b": "}"}} 完毕'), {"a": {"b": "}"}})
        for bad in ("", "not json", "[1,2]"):
            with self.assertRaises(ValidationError):
                extract_json(bad)

    def test_whitelist_and_malformed(self):
        cfg, r = setup()
        s = r.get_state()
        for bad in (
            {"actions": [{"type": "rm_rf"}]},
            {"actions": [{"type": "move_relative", "joints": {"foo": 1}}]},
            {"actions": [{"type": "move_relative", "joints": {"shoulder_lift": "x"}}]},
            {"actions": [{"type": "move_relative", "joints": {"shoulder_lift": float("nan")}}]},
            {"actions": "nope"},
            {"actions": [{"type": "wait"}]},
        ):
            with self.assertRaises(ValidationError, msg=str(bad)):
                validate_plan(bad, cfg, s, r.start_pose)

    def test_clamp_step_and_speed(self):
        cfg, r = setup()
        s = r.get_state()
        p = validate_plan({"reply": "x", "actions": [
            {"type": "move_relative", "joints": {"shoulder_lift": 90}, "duration_s": 0.1}]}, cfg, s, r.start_pose)
        a = p.actions[0]
        self.assertAlmostEqual(a["target"]["shoulder_lift"], s["shoulder_lift"] + 20)
        self.assertGreaterEqual(a["duration_s"], 20 / cfg.max_speed_deg_s)
        self.assertTrue(p.warnings)

    def test_limits_clamp(self):
        cfg, r = setup()
        s = r.get_state()
        p = validate_plan({"actions": [{"type": "move_absolute", "joints": {"shoulder_pan": 500}}]},
                          cfg, s, r.start_pose)
        self.assertLessEqual(p.actions[0]["target"]["shoulder_pan"], 20.0)  # 先限位再限步长
        p = validate_plan({"actions": [{"type": "gripper", "value": 999}]}, cfg, s, r.start_pose)
        self.assertLessEqual(p.actions[0]["value"], 100)

    def test_chained_steps_respect_limits(self):
        cfg, r = setup()
        s = r.get_state()
        acts = [{"type": "move_relative", "joints": {"shoulder_lift": 20}, "duration_s": 5}] * 6
        p = validate_plan({"actions": acts}, cfg, s, r.start_pose)
        for a in p.actions:
            self.assertLessEqual(a["target"]["shoulder_lift"], cfg.limits["shoulder_lift"][1])
        with self.assertRaises(ValidationError):  # 总时长超限
            validate_plan({"actions": acts * 2}, cfg, s, r.start_pose)

    def test_start_outside_limit_not_pulled(self):
        cfg, r = setup()  # elbow 起点 96.5 > 软限位 95.1
        s = r.get_state()
        p = validate_plan({"actions": [{"type": "move_relative", "joints": {"wrist_flex": 5}}]}, cfg, s, r.start_pose)
        self.assertEqual(p.actions[0]["target"]["elbow_flex"], s["elbow_flex"])

    def test_execute_mock_and_return(self):
        cfg, r = setup()
        s0 = r.get_state()
        p = validate_plan(json.loads(MockLLM().chat("", json.dumps({"instruction": "抬手"})).strip("`json\n")),
                          cfg, s0, r.start_pose)
        for a in p.actions:
            r.execute_action(a)
        self.assertEqual(r.get_state(), s0)  # 抬完又回起点
        # 每次写入相对上次不超过 driver 保险
        prev = s0
        for w in r.writes:
            for j in JOINTS:
                self.assertLessEqual(abs(w[j] - prev[j]), cfg.driver_max_relative_target)
            prev = w

    def test_raise_direction(self):
        cfg, r = setup()
        s0 = r.get_state()
        r.execute_action(validate_plan({"actions": [{"type": "move_relative",
                         "joints": {"shoulder_lift": 10, "elbow_flex": -10}, "duration_s": 3}]},
                         cfg, s0, r.start_pose).actions[0])
        s = r.get_state()
        self.assertGreater(s["shoulder_lift"], s0["shoulder_lift"])
        self.assertLess(s["elbow_flex"], s0["elbow_flex"])

    def test_request_shape(self):
        cfg, r = setup()
        req = build_request("hi", r.get_state(), r.start_pose, cfg)
        for k in ("instruction", "robot_state", "joint_limits", "available_actions", "image"):
            self.assertIn(k, req)
        self.assertIsNone(req["image"])
        self.assertIn("shoulder_lift", SYSTEM_PROMPT)

    def test_main_once_dry_run(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = hmain.main(["--dry-run", "--mock-llm", "--yes", "--once", "把手抬起来"])
        out = buf.getvalue()
        self.assertEqual(rc, 0)
        self.assertIn("向上 4 厘米", out)  # mock 的“抬”现在走 move_ee up
        self.assertIn("执行 3/3", out)


if __name__ == "__main__":
    unittest.main()
