"""运动学换算的离线测试：正/逆运动学一致性 + move_ee/move_ee_to 校验。

需要 URDF（harness/robot_model/）。FK 可用 placo 或纯 Python；不可用时自动跳过。

说明：SO101 的静止位（shoulder_lift≈-98.5 / elbow_flex≈96.5）是折叠位姿，附近雅可比接近奇异。
IK 现在沿直线逐小段做带限位的阻尼最小二乘迭代，所以静止位向前/向后也能解出来；
关节总变化超过单步上限时 validator 会自动拆成多段子动作。
"""
import math
import unittest

from harness.config import HarnessConfig
from harness.kinematics import get_kinematics, kinematics_error
from harness.protocol import build_request
from harness.robot import MockRobot
from harness.validator import ValidationError, validate_plan

KIN = get_kinematics()
REASON = kinematics_error() or "URDF / 运动学不可用"


def _dist(a, b) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


@unittest.skipIf(KIN is None, REASON)
class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.cfg = HarnessConfig.build(use_calibration=False)
        self.r = MockRobot(self.cfg)
        self.r.connect()

    def test_fk_ik_roundtrip(self):
        """IK 解回代 FK，应回到原位置（毫米级）。"""
        kin = get_kinematics()
        s = self.r.get_state()
        pos = kin.forward(s)
        self.assertEqual(len(pos), 3)
        joints = kin.inverse(s, pos)
        got = kin.forward(joints)
        self.assertLess(_dist(got, pos), 0.5)  # < 5mm

    def test_up_3cm_roundtrip(self):
        """“向上 3 厘米”：IK 算出的关节角再用 FK 算回，误差应 < 5mm。"""
        kin = get_kinematics()
        s = self.r.get_state()
        joints, start, target = kin.solve_ee_move(s, "up", 3.0)
        got = kin.forward(joints)
        self.assertLess(_dist(got, target), 0.5)   # < 5mm
        self.assertGreater(target[2], start[2])    # 向上 = z 增加

    def test_move_ee_validated_and_executed(self):
        s = self.r.get_state()
        plan = validate_plan({"reply": "x", "actions": [
            {"type": "move_ee", "direction": "up", "distance_cm": 3, "duration_s": 2}]},
            self.cfg, s, self.r.start_pose)
        a = plan.actions[0]
        self.assertEqual(a["type"], "move_ee")
        self.assertIn("target", a)
        self.assertIn("ee_from", a)
        self.assertIn("ee_to", a)
        self.r.execute_action(a)  # 走现有执行器（mock）
        kin = get_kinematics()
        end = kin.forward(self.r.get_state())
        self.assertLess(_dist(end, a["ee_to"]), 1.0)

    def test_move_ee_to_absolute(self):
        kin = get_kinematics()
        s = self.r.get_state()
        target = list(kin.forward(s))  # 原地，应可解
        plan = validate_plan({"actions": [{"type": "move_ee_to", "position_cm": target}]},
                             self.cfg, s, self.r.start_pose)
        self.assertEqual(plan.actions[0]["type"], "move_ee_to")
        self.assertAlmostEqual(_dist(plan.actions[0]["ee_to"], target), 0.0, delta=0.2)

    def test_move_ee_reject_step_limit(self):
        self.cfg.max_step_deg = 0.5  # 极小单步上限，逼出"超限拒绝"
        s = self.r.get_state()
        with self.assertRaises(ValidationError) as cm:
            validate_plan({"actions": [{"type": "move_ee", "direction": "up", "distance_cm": 2}]},
                          self.cfg, s, self.r.start_pose)
        self.assertIn("单步上限", str(cm.exception))

    def test_move_ee_reject_bad_direction(self):
        s = self.r.get_state()
        with self.assertRaises(ValidationError):
            validate_plan({"actions": [{"type": "move_ee", "direction": "north", "distance_cm": 3}]},
                          self.cfg, s, self.r.start_pose)

    def test_move_ee_reject_unreachable(self):
        s = self.r.get_state()
        with self.assertRaises(ValidationError):
            validate_plan({"actions": [{"type": "move_ee_to", "position_cm": [100.0, 0.0, 0.0]}]},
                          self.cfg, s, self.r.start_pose)

    def test_request_has_ee_position(self):
        req = build_request("hi", self.r.get_state(), self.r.start_pose, self.cfg)
        self.assertIn("ee_position_cm", req)
        self.assertIsNotNone(req["ee_position_cm"])
        self.assertEqual(len(req["ee_position_cm"]), 3)


    # ---------------- 2026-12-11 迭代 IK / 拆段 ----------------
    REST = {"shoulder_pan": 0.0, "shoulder_lift": -98.5, "elbow_flex": 96.5,
            "wrist_flex": 32.6, "wrist_roll": 0.0, "gripper": 0.0}
    RAISED = {"shoulder_pan": 0.0, "shoulder_lift": -70.0, "elbow_flex": 60.0,
              "wrist_flex": 10.0, "wrist_roll": 0.0, "gripper": 0.0}

    def _check_move(self, start, direction, dist):
        kin = get_kinematics()
        r = MockRobot(self.cfg, start=start)
        r.connect()
        p0 = kin.forward_precise(r.get_state())
        plan = validate_plan({"actions": [{"type": "move_ee", "direction": direction, "distance_cm": dist}]},
                             self.cfg, r.get_state(), r.start_pose)
        a = plan.actions[0]
        self.assertEqual(a["distance_cm"], dist)
        prev = r.get_state()
        for wp in a.get("waypoints", [{"target": a["target"]}]):  # 每段每关节 ≤ 单步上限
            for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"):
                self.assertLessEqual(abs(wp["target"][j] - prev[j]), self.cfg.max_step_deg + 1e-6)
            prev = wp["target"]
        r.execute_action(a)
        end = kin.forward_precise(r.get_state())
        vec = {"forward": (1, 0, 0), "backward": (-1, 0, 0), "up": (0, 0, 1), "down": (0, 0, -1),
               "left": (0, 1, 0), "right": (0, -1, 0)}[direction]
        want = [p0[k] + vec[k] * dist for k in range(3)]
        self.assertLess(_dist(end, want), 0.5)  # < 5mm
        return a

    def test_rest_forward_backward_roundtrip(self):
        for d in ("forward", "backward"):
            for dist in (3, 5):
                with self.subTest(d=d, dist=dist):
                    self._check_move(self.REST, d, dist)

    def test_raised_forward_backward(self):
        for d in ("forward", "backward"):
            with self.subTest(d=d):
                self._check_move(self.RAISED, d, 5)

    def test_forward_then_back_returns(self):
        """向前 5 再向后 5，夹爪回到原处（<5mm）。"""
        kin = get_kinematics()
        r = MockRobot(self.cfg, start=self.RAISED)
        r.connect()
        p0 = kin.forward_precise(r.get_state())
        plan = validate_plan({"actions": [{"type": "move_ee", "direction": "forward", "distance_cm": 5},
                                          {"type": "move_ee", "direction": "backward", "distance_cm": 5}]},
                             self.cfg, r.get_state(), r.start_pose)
        for a in plan.actions:
            r.execute_action(a)
        self.assertLess(_dist(kin.forward_precise(r.get_state()), p0), 0.5)

    def test_auto_split_segments(self):
        """静止位向前 5 厘米需要 shoulder_lift 变化远超 20°，应自动拆段而不是拒绝。"""
        a = self._check_move(self.REST, "forward", 5)
        self.assertGreater(a["segments"], 1)
        self.assertEqual(len(a["waypoints"]), a["segments"])
        total = abs(a["target"]["shoulder_lift"] - self.REST["shoulder_lift"])
        self.assertGreater(total, self.cfg.max_step_deg)
        self.assertGreaterEqual(a["duration_s"], total / self.cfg.max_speed_deg_s - 1e-6)

    def test_elbow_outside_limit_not_pushed_further(self):
        """起点 elbow 96.5 在软限位 95.1 外：任何路点都不能比 96.5 更往外。"""
        for d in ("forward", "backward", "up", "down", "left"):
            a = self._check_move(self.REST, d, 3)
            for wp in a.get("waypoints", [{"target": a["target"]}]):
                self.assertLessEqual(wp["target"]["elbow_flex"], self.REST["elbow_flex"] + 0.01)

    def test_unreachable_reports_max_distance(self):
        s = dict(self.REST)
        with self.assertRaises(ValidationError) as cm:  # 往下 10 厘米会穿过桌面，只能走 ~4，不到一半
            validate_plan({"actions": [{"type": "move_ee", "direction": "down", "distance_cm": 10}]},
                          self.cfg, s, s)
        msg = str(cm.exception)
        self.assertIn("最多只能走约", msg)
        self.assertIn("桌面", msg)
        with self.assertRaises(ValidationError) as cm:
            validate_plan({"actions": [{"type": "move_ee", "direction": "forward", "distance_cm": 11}]},
                          self.cfg, s, s)
        self.assertIn("上限", str(cm.exception))

    def test_partial_move_warns(self):
        """能走到一半以上：执行能走的部分，并在 warnings 里说明。"""
        s = dict(self.REST)
        plan = validate_plan({"actions": [{"type": "move_ee", "direction": "down", "distance_cm": 5}]},
                             self.cfg, s, s)
        a = plan.actions[0]
        self.assertLess(a["distance_cm"], 5)
        self.assertEqual(a["requested_distance_cm"], 5)
        self.assertTrue(any("只能走到" in w for w in plan.warnings))
        self.assertGreaterEqual(a["ee_to"][2], 1.0 - 0.05)

    def test_plan_1232_tissue(self):
        """复现 12-11 12:32（北京时间）那条“夹住那个纸巾”计划：以前第 4 步被拒，现在应整条通过。"""
        st = {"shoulder_pan": 1.45, "shoulder_lift": -100.75, "elbow_flex": 97.27,
              "wrist_flex": 31.91, "wrist_roll": -0.31, "gripper": 2.67}
        raw = ('{"reply":"x","actions":[{"type":"gripper","value":70,"duration_s":1},'
               '{"type":"move_ee","direction":"up","distance_cm":4,"duration_s":2},{"type":"wait","seconds":1},'
               '{"type":"move_ee","direction":"forward","distance_cm":5,"duration_s":2},{"type":"wait","seconds":1},'
               '{"type":"move_ee","direction":"forward","distance_cm":5,"duration_s":2},{"type":"wait","seconds":1},'
               '{"type":"move_ee","direction":"down","distance_cm":3,"duration_s":2},'
               '{"type":"gripper","value":0,"duration_s":1},{"type":"wait","seconds":1}]}')
        kin = get_kinematics()
        r = MockRobot(self.cfg, start=st)
        r.connect()
        plan = validate_plan(raw, self.cfg, r.get_state(), r.start_pose)
        self.assertEqual(len(plan.actions), 10)
        p0 = kin.forward_precise(r.get_state())
        for a in plan.actions:
            r.execute_action(a)
        want = [p0[0] + 10, p0[1], p0[2] + 4 - 3]
        self.assertLess(_dist(kin.forward_precise(r.get_state()), want), 0.5)


if __name__ == "__main__":
    unittest.main()
