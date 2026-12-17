"""SO-ARM101 运动学模块：正/逆运动学，把空间方向换算成关节角度。

职责（harness 负责算角度，LLM 只负责说方向和距离）：
- 正运动学 forward()：给定关节角度(度)，返回夹爪(gripper_frame_link)在基座坐标系里的位置 (x, y, z)，单位【厘米】。
- 逆运动学 inverse()：给定夹爪目标位置(厘米)和当前关节角度(度)，解出关节目标角度(度)。
- 方向换算 solve_ee_move()：由 move_ee 的 direction + distance_cm 算出关节目标。

坐标系（URDF base_link 系，单位米，这里对外统一转成厘米）：
- +Z 是 shoulder_pan 的转轴，即【竖直向上】。
- +X / +Y 是水平面两个方向。默认把 +X 当“前”、+Y 当“左”，但这套约定【必须在真机上标定】
  （见 README「坐标系标定」一节），标定后改本文件的 DIRECTION_VECTORS 即可，其余代码不用动。

正运动学后端：
- 优先 placo.RobotWrapper（Linux/macOS，有 wheels 时）
- 否则纯 Python + numpy 解析同一份 URDF（Windows / 无 placo 环境）
IK 始终是本文件的阻尼最小二乘，只依赖 FK + 数值雅可比。
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from harness.config import ARM_JOINTS, JOINTS
from harness.paths import resource_dir
from harness.urdf_fk import UrdfFK

URDF_PATH = resource_dir() / "robot_model" / "so101_new_calib.urdf"
TARGET_FRAME = "gripper_frame_link"

# 逆运动学只解这 5 个角度关节；gripper 是夹爪开合(0-100)，不影响夹爪空间位置，固定不动。
IK_JOINTS = list(ARM_JOINTS)  # ["shoulder_pan","shoulder_lift","elbow_flex","wrist_flex","wrist_roll"]

# ---- 方向映射（基座系，单位向量）----------------------------------------
# 待真机确认：下面把 +X 当作“前”、+Y 当作“左”。若真机标定结果不同，改这张表即可。
DIRECTION_VECTORS: dict[str, tuple[float, float, float]] = {
    "forward": (1.0, 0.0, 0.0),
    "backward": (-1.0, 0.0, 0.0),
    "left": (0.0, 1.0, 0.0),
    "right": (0.0, -1.0, 0.0),
    "up": (0.0, 0.0, 1.0),
    "down": (0.0, 0.0, -1.0),
}
DIRECTION_LABELS: dict[str, str] = {
    "forward": "向前", "backward": "向后", "left": "向左",
    "right": "向右", "up": "向上", "down": "向下",
}

# ---- 求解参数 ----------------------------------------------------------
_POS_TOL_CM = 0.3        # 终点：FK(解) 与目标的误差上限（厘米），超过视为不可达
_SEG_TOL_CM = 0.02       # 每个笛卡尔小段的收敛阈值（厘米）
_SEG_ACCEPT_CM = 0.08    # 小段误差超过这个就认为这一小段走不过去
_SEG_LEN_CM = 0.25       # 直线路径的默认小段长度（厘米）
_MIN_SEG_CM = 0.02       # 小段最短长度；再短还走不过去就判定为不可达
_MAX_SEG_JOINT_DEG = 4.0  # 单个小段里任一关节变化超过它就把小段对半再试（防跳变）
_DLS_LAMBDA = 0.2        # 阻尼最小二乘的阻尼系数（cm 量纲）
_DLS_ITERS = 60
_DLS_MAX_DQ_DEG = 3.0    # 每次迭代单关节最大改变量（度）
_NULL_GAIN = 0.05        # 零空间里拉回参考姿态（上一个解）的增益：偏好关节变化最小
Z_MIN_CM = 1.0           # 夹爪最低高度（base_link 系 z，厘米）；更低视为会撞桌面
# 参与求解的关节：wrist_roll 绕前臂轴旋转，对夹爪位置几乎没贡献，固定不动；gripper 也不动。
SOLVE_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"]


_placo = None
_placo_import_error: Exception | None = None


def _load_placo():
    """延迟导入 placo；失败只记录，不抛（让 get_kinematics 返回 None 走降级路径）。"""
    global _placo, _placo_import_error
    if _placo is not None or _placo_import_error is not None:
        return _placo
    try:
        import placo  # type: ignore[import-not-found]
    except Exception as e:  # noqa: BLE001
        _placo_import_error = e
        return None
    _placo = placo
    return _placo


class KinematicsError(Exception):
    """运动学不可用 / IK 不收敛 / 目标不可达等。"""


JOINT_CN = {"shoulder_pan": "底座旋转 shoulder_pan", "shoulder_lift": "大臂 shoulder_lift",
            "elbow_flex": "肘 elbow_flex", "wrist_flex": "腕俯仰 wrist_flex"}


@dataclass
class LinePath:
    """沿直线移动夹爪的求解结果。waypoints[0] 是起点，waypoints[-1] 是能走到的最远点。"""
    start_cm: tuple
    target_cm: tuple
    requested_cm: float              # 请求的直线长度
    reached_cm: float                # 实际能走到的长度
    waypoints: list                  # 每个点是完整 6 关节角度 dict（度）
    points_cm: list                  # 每个 waypoint 的 FK 位置（厘米）
    complete: bool
    reason: str | None = None        # 走不完时的中文原因
    final_error_cm: float = 0.0      # 终点（能走到的最远点）与该点在直线上的期望位置的误差

    @property
    def final(self) -> dict:
        return self.waypoints[-1]

    @property
    def end_cm(self) -> tuple:
        return tuple(round(float(v), 2) for v in self.points_cm[-1])

    @property
    def direction(self) -> np.ndarray:
        d = np.array(self.target_cm, float) - np.array(self.start_cm, float)
        n = np.linalg.norm(d)
        return d / n if n > 1e-9 else np.zeros(3)


class Kinematics:
    """正运动学（placo 或纯 Python URDF）+ 带关节限位的阻尼最小二乘(DLS)逆运动学。单例，内部有锁。

    为什么不用 placo 的 solver.solve()：从折叠的静止位出发，夹爪位置对关节的雅可比接近奇异，
    QP 一步解会发散或卡住。这里改成：直线路径拆成很多毫米级小段，每段从上一段的解出发做
    DLS 迭代（带软限位的主动集处理 + 零空间偏好“关节变化最小”），得到一串沿直线的关节路点。
    """

    def __init__(self, urdf_path: str | Path | None = None):
        path = Path(urdf_path or URDF_PATH)
        if not path.exists():
            raise KinematicsError(f"找不到 URDF：{path}")
        self._lock = threading.RLock()
        self._urdf_path = path
        self._backend = "numpy"
        self._robot = None
        self._fk = None
        self._has_gripper = False

        placo = _load_placo()
        if placo is not None:
            try:
                self._robot = placo.RobotWrapper(str(path))
                names = list(self._robot.joint_names())
                missing = [j for j in IK_JOINTS if j not in names]
                if missing:
                    raise KinematicsError(f"URDF 缺少关节 {missing}")
                self._has_gripper = "gripper" in names
                self._backend = "placo"
            except KinematicsError:
                raise
            except Exception:  # noqa: BLE001 — fall back to pure Python
                self._robot = None
                self._backend = "numpy"

        if self._backend == "numpy":
            try:
                self._fk = UrdfFK(path, TARGET_FRAME)
            except Exception as e:  # noqa: BLE001
                raise KinematicsError(f"URDF 正运动学初始化失败：{e}") from e
            chain_names = {j.name for j in self._fk.chain}
            missing = [j for j in IK_JOINTS if j not in chain_names]
            if missing:
                raise KinematicsError(f"URDF 缺少关节 {missing}")
            self._has_gripper = "gripper" in chain_names or "gripper" in self._fk.joint_names

    # ---- 内部：正运动学（不取整，厘米） ----
    def _fk_q(self, q4: np.ndarray, roll_deg: float) -> np.ndarray:
        if self._backend == "placo" and self._robot is not None:
            for name, v in zip(SOLVE_JOINTS, q4):
                self._robot.set_joint(name, float(np.deg2rad(v)))
            self._robot.set_joint("wrist_roll", float(np.deg2rad(roll_deg)))
            if self._has_gripper:
                self._robot.set_joint("gripper", 0.0)
            self._robot.update_kinematics()
            return np.array(self._robot.get_T_world_frame(TARGET_FRAME))[:3, 3] * 100.0
        assert self._fk is not None
        q_rad = {name: float(np.deg2rad(v)) for name, v in zip(SOLVE_JOINTS, q4)}
        q_rad["wrist_roll"] = float(np.deg2rad(roll_deg))
        if self._has_gripper:
            q_rad["gripper"] = 0.0
        return self._fk.position(q_rad) * 100.0

    def _jac(self, q4: np.ndarray, roll: float) -> np.ndarray:
        """数值雅可比（厘米/度），中心差分。"""
        J = np.zeros((3, len(q4)))
        h = 1e-3
        for i in range(len(q4)):
            a = q4.copy(); a[i] += h
            b = q4.copy(); b[i] -= h
            J[:, i] = (self._fk_q(a, roll) - self._fk_q(b, roll)) / (2 * h)
        return J

    def _solve_point(self, q0, target, lo, hi, qref, roll):
        """带限位的 DLS 迭代，求 FK(q)=target。返回 (q, 误差cm)。"""
        q = q0.copy()
        n = len(q)
        for _ in range(_DLS_ITERS):
            e = target - self._fk_q(q, roll)
            if np.linalg.norm(e) < _SEG_TOL_CM:
                break
            J = self._jac(q, roll)
            free = np.ones(n, bool)
            dq = np.zeros(n)
            for _k in range(n):  # 主动集：把会顶出限位的关节锁住再解
                Jf = J[:, free]
                dqf = Jf.T @ np.linalg.solve(Jf @ Jf.T + _DLS_LAMBDA ** 2 * np.eye(3), e)
                Jp = Jf.T @ np.linalg.inv(Jf @ Jf.T + 1e-6 * np.eye(3))
                N = np.eye(int(free.sum())) - Jp @ Jf
                dqf = dqf + N @ (_NULL_GAIN * (qref[free] - q[free]))
                dq = np.zeros(n)
                dq[free] = dqf
                qn = q + dq
                bad = free & (((qn < lo - 1e-9) & (dq < 0)) | ((qn > hi + 1e-9) & (dq > 0)))
                if not bad.any():
                    break
                free &= ~bad
                if not free.any():
                    dq = np.zeros(n)
                    break
            m = float(np.abs(dq).max()) if n else 0.0
            if m < 1e-7:
                break
            if m > _DLS_MAX_DQ_DEG:
                dq *= _DLS_MAX_DQ_DEG / m
            q = np.clip(q + dq, lo, hi)
        return q, float(np.linalg.norm(target - self._fk_q(q, roll)))

    def _bounds(self, state: dict, bounds: dict | None):
        """软限位；起点已在限位外的关节，范围放宽到恰好包含起点（只能保持或往里走）。"""
        from harness.config import DEFAULT_LIMITS
        lim = bounds or DEFAULT_LIMITS
        lo = np.array([min(float(lim[j][0]), float(state[j])) for j in SOLVE_JOINTS])
        hi = np.array([max(float(lim[j][1]), float(state[j])) for j in SOLVE_JOINTS])
        return lo, hi

    # ---- 对外 ----
    def forward(self, joint_state: dict) -> tuple[float, float, float]:
        """正运动学：关节角度(度) -> 夹爪位置 (x, y, z) 厘米（保留 2 位小数）。"""
        return tuple(round(float(v), 2) for v in self.forward_precise(joint_state))

    def forward_precise(self, joint_state: dict) -> np.ndarray:
        with self._lock:
            q = np.array([float(joint_state[j]) for j in SOLVE_JOINTS])
            return self._fk_q(q, float(joint_state.get("wrist_roll", 0.0)))

    def plan_line(self, current_joint_state: dict, target_xyz_cm, bounds: dict | None = None) -> LinePath:
        """夹爪从当前位置沿直线走向 target，逐小段求 IK。走不完时返回能走到的最远处和原因（不抛异常）。"""
        st = {j: float(current_joint_state.get(j, 0.0)) for j in JOINTS}
        roll = st["wrist_roll"]
        with self._lock:
            lo, hi = self._bounds(st, bounds)
            q = np.array([st[j] for j in SOLVE_JOINTS])
            p0 = self._fk_q(q, roll)
            tgt = np.array([float(v) for v in target_xyz_cm])
            d = tgt - p0
            L = float(np.linalg.norm(d))
            u = d / L if L > 1e-9 else np.zeros(3)

            def mk(qv):
                s = dict(st)
                for j, v in zip(SOLVE_JOINTS, qv):
                    s[j] = float(v)
                return s

            wps, pts = [mk(q)], [p0.copy()]
            reason = None
            L_eff = L
            if u[2] < -1e-9:  # 向下：不能低于桌面安全高度
                s_floor = (p0[2] - Z_MIN_CM) / (-u[2])
                if s_floor < L:
                    L_eff = max(0.0, s_floor)
                    reason = f"再往下会低于桌面安全高度（夹爪 z 不能低于 {Z_MIN_CM:g} 厘米）"
            s = 0.0
            seg = _SEG_LEN_CM
            while s < L_eff - 1e-9:
                s_next = min(L_eff, s + seg)
                goal = p0 + u * s_next
                qn, err = self._solve_point(q, goal, lo, hi, q, roll)
                jump = float(np.abs(qn - q).max())
                if err <= _SEG_ACCEPT_CM and jump <= _MAX_SEG_JOINT_DEG:
                    q, s = qn, s_next
                    wps.append(mk(q)); pts.append(self._fk_q(q, roll))
                    seg = min(_SEG_LEN_CM, seg * 2)
                    continue
                if seg > _MIN_SEG_CM:
                    seg = max(_MIN_SEG_CM, seg / 2)
                    continue
                # 走不过去：分析原因
                at = [JOINT_CN[j] for k, j in enumerate(SOLVE_JOINTS)
                      if q[k] <= lo[k] + 0.5 or q[k] >= hi[k] - 0.5]
                if at:
                    reason = "、".join(at) + " 已到软限位"
                elif err > _SEG_ACCEPT_CM:
                    reason = "超出机械臂工作空间（够不到）"
                else:
                    reason = "接近奇异位形，关节需要突变"
                break
            final_err = float(np.linalg.norm(pts[-1] - (p0 + u * s)))
        complete = s >= L - 1e-6 and reason is None
        return LinePath(start_cm=tuple(round(float(v), 2) for v in p0),
                        target_cm=tuple(round(float(v), 3) for v in tgt),
                        requested_cm=round(L, 3), reached_cm=round(s, 2),
                        waypoints=[{j: round(w[j], 3) for j in JOINTS} for w in wps],
                        points_cm=pts, complete=complete,
                        reason=None if complete else reason, final_error_cm=final_err)

    def path_deviation_cm(self, qa: dict, qb: dict, line_p0, line_u, samples: int = 4) -> float:
        """关节空间线性插值 qa→qb 时，夹爪偏离给定直线的最大距离（厘米）。执行器就是这样插值的。"""
        p0 = np.array(line_p0, float)
        u = np.array(line_u, float)
        worst = 0.0
        for k in range(1, samples + 1):
            t = k / (samples + 1)
            s = {j: qa[j] + (qb[j] - qa[j]) * t for j in JOINTS}
            p = self.forward_precise(s) - p0
            if np.linalg.norm(u) > 1e-9:
                p = p - u * float(p @ u)
            worst = max(worst, float(np.linalg.norm(p)))
        return worst

    def plan_ee_move(self, current_joint_state: dict, direction: str, distance_cm: float,
                     bounds: dict | None = None) -> LinePath:
        if direction not in DIRECTION_VECTORS:
            raise KinematicsError(f"未知方向 {direction!r}，可选: {sorted(DIRECTION_VECTORS)}")
        if not isinstance(distance_cm, (int, float)) or not math.isfinite(distance_cm) or distance_cm < 0:
            raise KinematicsError(f"distance_cm 必须是非负有限数，收到 {distance_cm!r}")
        start = self.forward_precise(current_joint_state)
        vec = np.array(DIRECTION_VECTORS[direction], float)
        return self.plan_line(current_joint_state, start + vec * float(distance_cm), bounds)

    def plan_ee_to(self, current_joint_state: dict, position_cm, bounds: dict | None = None) -> LinePath:
        if not (isinstance(position_cm, (list, tuple)) and len(position_cm) == 3):
            raise KinematicsError(f"position_cm 需要 [x, y, z]，收到 {position_cm!r}")
        try:
            target = tuple(float(v) for v in position_cm)
        except (TypeError, ValueError):
            raise KinematicsError(f"position_cm 需要三个数字，收到 {position_cm!r}")
        if any(not math.isfinite(v) for v in target):
            raise KinematicsError(f"position_cm 需要有限数字，收到 {position_cm!r}")
        return self.plan_line(current_joint_state, target, bounds)

    def _require_complete(self, path: LinePath) -> dict:
        if not path.complete or path.final_error_cm > _POS_TOL_CM:
            raise KinematicsError(
                f"目标 {tuple(round(v, 1) for v in path.target_cm)} cm 沿直线走不到："
                f"最多能走 {path.reached_cm:.1f} / {path.requested_cm:.1f} 厘米（{path.reason or '误差过大'}）")
        return {j: round(path.final[j], 2) for j in JOINTS}

    def inverse(self, current_joint_state: dict, target_xyz_cm, bounds: dict | None = None) -> dict:
        """逆运动学：当前关节(度) + 目标位置(厘米) -> 关节目标(度)。沿直线逐段迭代求解，gripper/wrist_roll 不变。"""
        return self._require_complete(self.plan_line(current_joint_state, target_xyz_cm, bounds))

    def solve_ee_move(self, current_joint_state: dict, direction: str,
                      distance_cm: float) -> tuple[dict, tuple, tuple]:
        """move_ee：由方向和距离算关节目标。返回 (目标关节度, 起点 cm, 目标点 cm)。不可达抛 KinematicsError。"""
        path = self.plan_ee_move(current_joint_state, direction, distance_cm)
        return self._require_complete(path), path.start_cm, path.target_cm

    def solve_ee_to(self, current_joint_state: dict, position_cm) -> tuple[dict, tuple, tuple]:
        path = self.plan_ee_to(current_joint_state, position_cm)
        return self._require_complete(path), path.start_cm, path.target_cm


# ---- 单例 ----
_kin: Kinematics | None = None
_kin_error: str | None = None
_kin_lock = threading.Lock()


def get_kinematics() -> Kinematics | None:
    """惰性加载运动学单例。不可用（缺 URDF 等）返回 None 并缓存原因。"""
    global _kin, _kin_error
    if _kin is not None or _kin_error is not None:
        return _kin
    with _kin_lock:
        if _kin is not None or _kin_error is not None:
            return _kin
        try:
            _kin = Kinematics()
        except KinematicsError as e:
            _kin_error = str(e)
            return None
        except Exception as e:  # noqa: BLE001
            _kin_error = f"运动学初始化失败：{e}"
            return None
        return _kin


def kinematics_backend() -> str | None:
    """'placo' | 'numpy' | None if unavailable."""
    kin = get_kinematics()
    return None if kin is None else kin._backend


def kinematics_error() -> str | None:
    """返回运动学不可用的原因（用于在报错里说明）。"""
    if _kin_error is None and _kin is None:
        get_kinematics()
    return _kin_error
