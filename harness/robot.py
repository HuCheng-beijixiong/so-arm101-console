"""机械臂接口：SO101Robot（真机）和 MockRobot（--dry-run）。

两者接口一致：connect / get_state / execute_action / return_to_start / disconnect。
状态与动作键使用关节名（不带 .pos），单位：度，gripper 为 0-100。
"""
from __future__ import annotations

import math
import threading
import time

from harness.config import JOINTS, HarnessConfig


def _smoothstep(a: float) -> float:
    return a * a * (3 - 2 * a)


class BaseRobot:
    def __init__(self, cfg: HarnessConfig):
        self.cfg = cfg
        self.start_pose: dict[str, float] | None = None
        self.poses: dict[str, dict[str, float]] = {}
        self.stop_requested = False
        self.torque_enabled = True
        # 串行化对电机总线的读写：图形前端会在运动过程中轮询关节状态
        self._io_lock = threading.RLock()

    # ---- 子类实现 ----
    def _connect(self): ...
    def _disconnect(self): ...
    def _read(self) -> dict[str, float]: ...
    def _write(self, target: dict[str, float]): ...
    def _sleep(self, s: float):
        time.sleep(s)

    # ---- 公共 ----
    def connect(self):
        with self._io_lock:
            self._connect()
        self.start_pose = self.get_state()
        self.poses = {"start": dict(self.start_pose), "rest": dict(self.start_pose)}
        return self.start_pose

    def disconnect(self):
        with self._io_lock:
            self._disconnect()

    def get_state(self) -> dict[str, float]:
        with self._io_lock:
            return {j: round(float(v), 2) for j, v in self._read().items()}

    def goto(self, target: dict[str, float], duration_s: float):
        """平滑插值到 target（缺省关节保持不动）。"""
        cur = self.get_state()
        tgt = {j: float(target.get(j, cur[j])) for j in JOINTS}
        n = max(1, int(duration_s * self.cfg.control_hz))
        dt = duration_s / n
        for i in range(1, n + 1):
            if self.stop_requested:
                return
            a = _smoothstep(i / n)
            with self._io_lock:
                self._write({j: cur[j] + (tgt[j] - cur[j]) * a for j in JOINTS})
            self._sleep(dt)

    def execute_action(self, act: dict):
        """执行一个【已通过 validator】的动作，不做额外校验。"""
        t = act["type"]
        cartesian = ("move_ee", "move_ee_to", "move_to_xyz", "move_to_pixel")
        if t in cartesian and act.get("waypoints"):
            # 方向/绝对位置动作被 validator 拆成多段子动作（每段每关节 ≤ 单步上限，夹爪沿直线），依次执行
            for wp in act["waypoints"]:
                if self.stop_requested:
                    return
                self.goto(wp["target"], wp["duration_s"])
        elif t in ("move_relative", "move_absolute", *cartesian):
            # 笛卡尔动作在 validator 里已被换算成 target（全关节绝对角度）
            self.goto(act["target"], act["duration_s"])
        elif t == "gripper":
            self.goto({"gripper": act["value"]}, act["duration_s"])
        elif t == "wait":
            self._sleep(act["seconds"])
        elif t == "return_to_start":
            self.return_to_start(act["duration_s"])
        else:
            raise ValueError(f"unknown action type {t}")

    def return_to_start(self, duration_s: float = 4.0):
        self.goto(self.poses["start"], duration_s)

    def distance_from_start(self) -> float:
        cur = self.get_state()
        return max(abs(cur[j] - self.start_pose[j]) for j in JOINTS if j != "gripper")

    def torque_status(self) -> dict:
        return {
            "supported": False,
            "enabled": bool(self.torque_enabled),
            "mock": True,
            "connected": True,
        }

    def set_torque(self, enabled: bool) -> dict:
        """默认实现：记录状态。模拟臂没有真实力矩。"""
        self.torque_enabled = bool(enabled)
        return self.torque_status()


class MockRobot(BaseRobot):
    """不接硬件：内存里模拟状态；模拟时间不真睡（fast=True）。"""

    def __init__(self, cfg: HarnessConfig, fast: bool = True, start: dict | None = None):
        super().__init__(cfg)
        self.fast = fast
        self._state = dict(start or {
            "shoulder_pan": 0.0, "shoulder_lift": -98.5, "elbow_flex": 96.5,
            "wrist_flex": 32.6, "wrist_roll": 0.0, "gripper": 0.0,
        })
        self.writes: list[dict] = []
        self.sim_time = 0.0

    def _connect(self):
        print("[MockRobot] 已连接（模拟，不会动真机）")

    def _disconnect(self):
        print("[MockRobot] 已断开")

    def _read(self):
        return dict(self._state)

    def _write(self, target):
        self.writes.append(dict(target))
        self._state = dict(target)

    def _sleep(self, s):
        self.sim_time += s
        if not self.fast:
            time.sleep(s)

    def torque_status(self) -> dict:
        return {
            "supported": True,
            "enabled": bool(self.torque_enabled),
            "mock": True,
            "connected": True,
            "note": "模拟机械臂没有真实力矩，开关仅作演示；采集仍使用当前正运动学坐标。",
        }

    def set_torque(self, enabled: bool) -> dict:
        self.torque_enabled = bool(enabled)
        return self.torque_status()


class SO101Robot(BaseRobot):
    """真机封装。仅在这里才 import lerobot / 连接串口。"""

    def __init__(self, cfg: HarnessConfig):
        super().__init__(cfg)
        self._robot = None

    def _connect(self):
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

        rc = SO101FollowerConfig(
            port=self.cfg.port,
            id=self.cfg.robot_id,
            use_degrees=True,
            max_relative_target=self.cfg.driver_max_relative_target,
            disable_torque_on_disconnect=True,
        )
        self._robot = SO101Follower(rc)
        self._robot.connect(calibrate=False)  # 用已有校准文件，不进入交互式校准
        if not self._robot.is_calibrated:
            self._robot.disconnect()
            raise RuntimeError("机械臂未校准或校准文件与 --id 不匹配，请先校准（lerobot-calibrate）")

    def _disconnect(self):
        if self._robot is not None and self._robot.is_connected:
            self._robot.disconnect()

    def _read(self):
        obs = self._robot.get_observation()
        return {j: obs[f"{j}.pos"] for j in JOINTS}

    def _write(self, target):
        if not self.torque_enabled:
            return
        self._robot.send_action({f"{j}.pos": v for j, v in target.items()})

    def torque_status(self) -> dict:
        connected = bool(self._robot is not None and getattr(self._robot, "is_connected", False))
        return {
            "supported": True,
            "enabled": bool(self.torque_enabled),
            "mock": False,
            "connected": connected,
        }

    def set_torque(self, enabled: bool) -> dict:
        enabled = bool(enabled)
        if self._robot is None or not getattr(self._robot, "is_connected", False):
            raise RuntimeError("真机未连接，无法切换力矩")
        bus = getattr(self._robot, "bus", None)
        if bus is None:
            raise RuntimeError("当前机械臂驱动没有力矩接口")
        with self._io_lock:
            if enabled:
                # 先把目标位置写成当前关节角，再上力矩，避免手臂突然弹回旧目标
                try:
                    current = self._read()
                    self._robot.send_action({f"{j}.pos": v for j, v in current.items()})
                except Exception:  # noqa: BLE001
                    pass
                if hasattr(bus, "enable_torque"):
                    bus.enable_torque()
                else:
                    raise RuntimeError("当前机械臂驱动无法恢复力矩")
                self.torque_enabled = True
            else:
                if hasattr(bus, "disable_torque"):
                    bus.disable_torque()
                else:
                    raise RuntimeError("当前机械臂驱动无法释放力矩")
                self.torque_enabled = False
        return self.torque_status()
