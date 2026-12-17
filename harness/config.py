"""集中配置：端口、robot id、关节软限位、步长上限、速度。

软限位优先从校准文件推导（校准范围内缩 CALIB_MARGIN_DEG 度），找不到校准文件则用 DEFAULT_LIMITS。
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field
from pathlib import Path

from harness.paths import PACKAGE_DIR, default_serial_port, log_dir

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM_JOINTS = JOINTS[:-1]  # 角度类关节（度）；gripper 是 0-100

HARNESS_DIR = PACKAGE_DIR


def __getattr__(name: str):
    """Lazy LOG_DIR so packaged path is resolved when first accessed."""
    if name == "LOG_DIR":
        return log_dir()
    raise AttributeError(name)

# 根据 my_follower 校准(度, use_degrees=True)算出的硬件范围再缩小 3 度，作为兜底默认值
# 度 = (raw - mid) * 360 / 4095
DEFAULT_LIMITS: dict[str, tuple[float, float]] = {
    "shoulder_pan": (-103.0, 103.0),
    "shoulder_lift": (-100.7, 100.7),
    "elbow_flex": (-95.1, 95.1),   # 实测静止位 ~96.5，见 REST_HINT；起点超限时只会限制"继续往外"
    "wrist_flex": (-100.7, 100.7),
    "wrist_roll": (-170.0, 170.0),
    "gripper": (0.0, 100.0),
}
CALIB_MARGIN_DEG = 3.0

# 实机观察到的静止位（仅供提示词参考，真实起点以连接时读取的为准）
REST_HINT = {"shoulder_lift": -98.5, "elbow_flex": 96.5, "wrist_flex": 32.6}


def _calib_candidates(robot_id: str) -> list[Path]:
    base = Path(os.environ.get("HF_LEROBOT_HOME", Path.home() / ".cache/huggingface/lerobot"))
    roots = [base / "calibration/robots/so_follower", base / "calibration/robots/so101_follower"]
    return [r / f"{robot_id}.json" for r in roots]


def limits_from_calibration(robot_id: str, margin: float = CALIB_MARGIN_DEG):
    """从校准 json 推导度数范围；失败返回 None。"""
    for path in _calib_candidates(robot_id):
        if not path.exists():
            continue
        try:
            data = json.loads(path.read_text())
            out = {}
            for j in ARM_JOINTS:
                lo, hi = data[j]["range_min"], data[j]["range_max"]
                half = (hi - lo) / 2 * 360 / 4095
                out[j] = (round(-half + margin, 1), round(half - margin, 1))
            out["gripper"] = (0.0, 100.0)
            return out
        except Exception:
            return None
    return None


@dataclass
class HarnessConfig:
    port: str = field(default_factory=default_serial_port)
    robot_id: str = "my_follower"
    limits: dict = field(default_factory=lambda: dict(DEFAULT_LIMITS))
    max_step_deg: float = 20.0       # 单个动作里单个关节相对"当前(模拟)位置"最大变化量
    max_gripper_step: float = 60.0
    default_speed_deg_s: float = 15.0  # 未给 duration 时用的速度
    max_speed_deg_s: float = 40.0      # 速度硬上限；duration 太短会被拉长
    min_duration_s: float = 0.5
    max_wait_s: float = 10.0
    max_actions: int = 10
    max_plan_duration_s: float = 40.0
    control_hz: float = 30.0
    driver_max_relative_target: float = 5.0  # 传给 lerobot 的最后一道保险（每次 send_action 单关节上限）

    @classmethod
    def build(cls, port=None, robot_id=None, use_calibration=True, **kw):
        cfg = cls(**kw)
        if port:
            cfg.port = port
        if robot_id:
            cfg.robot_id = robot_id
        if use_calibration:
            lim = limits_from_calibration(cfg.robot_id)
            if lim:
                # 与默认值取交集，校准推导只会更严格不会更宽松
                cfg.limits = {
                    j: (max(lim[j][0], DEFAULT_LIMITS[j][0]), min(lim[j][1], DEFAULT_LIMITS[j][1]))
                    for j in JOINTS
                }
        return cfg
