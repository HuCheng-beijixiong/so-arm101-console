"""When placo is installed, pure-Python URDF FK must match within 0.1 mm."""
from __future__ import annotations

import unittest

import numpy as np

from harness.kinematics import URDF_PATH, TARGET_FRAME, _load_placo
from harness.urdf_fk import UrdfFK

POSES = [
    {"shoulder_pan": 0.0, "shoulder_lift": -98.5, "elbow_flex": 96.5,
     "wrist_flex": 32.6, "wrist_roll": 0.0, "gripper": 0.0},
    {"shoulder_pan": 10.0, "shoulder_lift": -70.0, "elbow_flex": 60.0,
     "wrist_flex": 10.0, "wrist_roll": 5.0, "gripper": 0.0},
    {"shoulder_pan": -30.0, "shoulder_lift": -50.0, "elbow_flex": 40.0,
     "wrist_flex": -20.0, "wrist_roll": 90.0, "gripper": 50.0},
    {"shoulder_pan": 45.0, "shoulder_lift": -20.0, "elbow_flex": 10.0,
     "wrist_flex": 0.0, "wrist_roll": -45.0, "gripper": 0.0},
]


@unittest.skipIf(_load_placo() is None, "placo not installed")
class FkParityTests(unittest.TestCase):
    def test_numpy_fk_matches_placo_within_0_1_mm(self):
        placo = _load_placo()
        robot = placo.RobotWrapper(str(URDF_PATH))
        fk = UrdfFK(URDF_PATH, TARGET_FRAME)
        worst_mm = 0.0
        for pose in POSES:
            for name, deg in pose.items():
                if name in robot.joint_names():
                    robot.set_joint(name, float(np.deg2rad(deg)))
            robot.update_kinematics()
            p_placo = np.array(robot.get_T_world_frame(TARGET_FRAME))[:3, 3]
            q = {k: float(np.deg2rad(v)) for k, v in pose.items()}
            p_np = fk.position(q)
            err_mm = float(np.linalg.norm(p_placo - p_np) * 1000.0)
            worst_mm = max(worst_mm, err_mm)
            self.assertLess(err_mm, 0.1, msg=f"pose={pose} err_mm={err_mm}")
        print(f"FK parity worst error: {worst_mm:.6e} mm")


if __name__ == "__main__":
    unittest.main()
