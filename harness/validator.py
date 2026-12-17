"""校验并规范化 LLM 返回的计划。

- 解析：容忍 ```json 围栏和前后多余文字（取第一个平衡的 {...}）。
- 白名单 action type / 关节名；数值必须是有限数。
- 沿计划"模拟"状态：每个关节目标先夹到软限位，再夹到相对（模拟）当前位置 max_step_deg，
  再由速度上限拉长 duration。所有被改动的地方都写进 warnings。
- 起点若落在软限位外（如肘静止位 96.5），限位会放宽到包含起点，避免莫名其妙地被拉回。
- 校验输出：Plan(reply, actions[规范化后], warnings)。严重格式错误抛 ValidationError。
"""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field

from harness.config import ARM_JOINTS, JOINTS, HarnessConfig
from harness.kinematics import KinematicsError, get_kinematics, kinematics_error

ALLOWED_TYPES = {"move_relative", "move_absolute", "move_ee", "move_ee_to",
                 "gripper", "wait", "return_to_start"}


class ValidationError(Exception):
    pass


@dataclass
class Plan:
    reply: str
    actions: list = field(default_factory=list)  # 规范化动作，含 target/duration_s
    warnings: list = field(default_factory=list)
    total_duration_s: float = 0.0


def extract_json(text: str) -> dict:
    """从 LLM 文本里尽力提取 JSON 对象。"""
    if text is None:
        raise ValidationError("LLM 返回为空")
    s = text.strip()
    s = re.sub(r"^```(?:json)?\s*|\s*```$", "", s, flags=re.I).strip()
    try:
        obj = json.loads(s)
    except json.JSONDecodeError:
        obj = None
        start = s.find("{")
        while start != -1 and obj is None:
            depth, in_str, esc = 0, False, False
            for i in range(start, len(s)):
                c = s[i]
                if in_str:
                    if esc:
                        esc = False
                    elif c == "\\":
                        esc = True
                    elif c == '"':
                        in_str = False
                    continue
                if c == '"':
                    in_str = True
                elif c == "{":
                    depth += 1
                elif c == "}":
                    depth -= 1
                    if depth == 0:
                        try:
                            obj = json.loads(s[start:i + 1])
                        except json.JSONDecodeError:
                            pass
                        break
            start = s.find("{", start + 1) if obj is None else -1
        if obj is None:
            raise ValidationError(f"无法从 LLM 回复中解析 JSON: {text[:200]!r}")
    if not isinstance(obj, dict):
        raise ValidationError("LLM 回复的 JSON 不是对象")
    return obj


def _num(v, what):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValidationError(f"{what} 必须是有限数字，收到 {v!r}")
    return float(v)


def _eff_limits(cfg: HarnessConfig, start: dict):
    out = {}
    for j in JOINTS:
        lo, hi = cfg.limits[j]
        out[j] = (min(lo, start[j]), max(hi, start[j]))
    return out


# ---- move_ee / move_ee_to ---------------------------------------------------
MAX_EE_MOVE_CM = 10.0      # 单个 move_ee 的 distance_cm 上限
MAX_EE_TO_CM = 15.0        # 单个 move_ee_to 离当前夹爪的直线距离上限
MAX_EE_SEGMENTS = 12       # 一个方向动作最多拆成几段子动作
EE_PATH_DEV_CM = 0.5       # 子动作在关节空间插值时，夹爪偏离直线的容忍（厘米）
EE_POS_TOL_CM = 0.3        # 终点误差上限（厘米）
EE_SEG_MIN_S = 0.3         # 每段子动作最短用时
PARTIAL_MIN_FRACTION = 0.5  # 走不完时：能走到请求距离的一半以上（且 ≥1 厘米）就执行能走的部分


def _split_ee_path(kin, path, cfg: HarnessConfig, i: int) -> list:
    """把稠密的直线关节路点合并成若干子动作：每段每关节 ≤ max_step_deg，且插值不偏离直线太多。
    返回子动作终点（关节 dict）列表，不含起点。"""
    wps = path.waypoints
    if len(wps) <= 1:
        return []
    u = path.direction
    p0 = path.start_cm
    out = []
    a = 0
    while a < len(wps) - 1:
        best = None
        for c in range(a + 1, len(wps)):
            md = max(abs(wps[c][j] - wps[a][j]) for j in ARM_JOINTS)
            if md > cfg.max_step_deg:
                break
            if c > a + 1 and kin.path_deviation_cm(wps[a], wps[c], p0, u) > EE_PATH_DEV_CM:
                break
            best = c
        if best is None:
            raise ValidationError(
                f"#{i} 方向动作每段关节变化超过单步上限 {cfg.max_step_deg:g}°，无法拆分，请减小距离")
        out.append(wps[best])
        a = best
        if len(out) > MAX_EE_SEGMENTS:
            raise ValidationError(
                f"#{i} 方向动作需要拆成 {MAX_EE_SEGMENTS} 段以上（单步上限 {cfg.max_step_deg:g}°），"
                f"请减小距离或拆成多步")
    return out



def validate_plan(raw, cfg: HarnessConfig, state: dict, start_pose: dict) -> Plan:
    obj = extract_json(raw) if isinstance(raw, str) else raw
    if not isinstance(obj, dict):
        raise ValidationError("计划必须是 JSON 对象")
    reply = obj.get("reply", "")
    if not isinstance(reply, str):
        reply = str(reply)
    acts = obj.get("actions", [])
    if acts is None:
        acts = []
    if not isinstance(acts, list):
        raise ValidationError('"actions" 必须是列表')
    plan = Plan(reply=reply)
    if len(acts) > cfg.max_actions:
        plan.warnings.append(f"动作数 {len(acts)} 超过上限 {cfg.max_actions}，已截断")
        acts = acts[: cfg.max_actions]

    limits = _eff_limits(cfg, start_pose)
    sim = {j: float(state[j]) for j in JOINTS}
    total = 0.0

    def fit_move(i, target_in: dict, duration, kind):
        """target_in: 仅含被指定关节的绝对目标。返回规范化 target(全关节) 和 duration。"""
        tgt = dict(sim)
        for j, v in target_in.items():
            lo, hi = limits[j]
            nv = min(max(v, lo), hi)
            if nv != v:
                plan.warnings.append(f"#{i} {j}: {v:.1f} 超出限位 [{lo:.1f},{hi:.1f}]，夹到 {nv:.1f}")
            step = cfg.max_gripper_step if j == "gripper" else cfg.max_step_deg
            d = nv - sim[j]
            if abs(d) > step:
                nv2 = sim[j] + math.copysign(step, d)
                plan.warnings.append(f"#{i} {j}: 单步变化 {d:.1f} 超过 {step:g}，截断到 {nv2:.1f}")
                nv = nv2
            tgt[j] = round(nv, 2)
        max_d = max((abs(tgt[j] - sim[j]) for j in JOINTS), default=0.0)
        min_dur = max(cfg.min_duration_s, max_d / cfg.max_speed_deg_s)
        if duration is None:
            dur = max(min_dur, max_d / cfg.default_speed_deg_s)
        else:
            dur = _num(duration, f"#{i} duration_s")
            if dur < min_dur:
                plan.warnings.append(f"#{i} duration {dur:.1f}s 太快，拉长到 {min_dur:.1f}s")
                dur = min_dur
        return tgt, round(dur, 2)

    for i, a in enumerate(acts, 1):
        if not isinstance(a, dict):
            raise ValidationError(f"#{i} 动作必须是对象")
        t = a.get("type")
        if t not in ALLOWED_TYPES:
            raise ValidationError(f"#{i} 未知动作类型 {t!r}，允许: {sorted(ALLOWED_TYPES)}")
        if t in ("move_relative", "move_absolute"):
            joints = a.get("joints")
            if not isinstance(joints, dict) or not joints:
                raise ValidationError(f'#{i} {t} 需要非空的 "joints" 对象')
            tin = {}
            for j, v in joints.items():
                if j not in JOINTS:
                    raise ValidationError(f"#{i} 未知关节 {j!r}，允许: {JOINTS}")
                v = _num(v, f"#{i} {j}")
                tin[j] = sim[j] + v if t == "move_relative" else v
            tgt, dur = fit_move(i, tin, a.get("duration_s"), t)
            act = {"type": t, "target": tgt, "duration_s": dur, "joints": joints}
        elif t == "gripper":
            v = _num(a.get("value"), f"#{i} gripper.value")
            tgt, dur = fit_move(i, {"gripper": v}, a.get("duration_s"), t)
            act = {"type": t, "value": tgt["gripper"], "target": tgt, "duration_s": dur}
        elif t in ("move_ee", "move_ee_to"):
            kin = get_kinematics()
            if kin is None:
                raise ValidationError(f"#{i} {t} 需要运动学模块，但当前不可用：{kinematics_error()}")
            from harness.kinematics import DIRECTION_LABELS
            try:
                if t == "move_ee":
                    direction = a.get("direction")
                    if not isinstance(direction, str):
                        raise ValidationError(f"#{i} move_ee 需要字符串字段 direction")
                    distance = _num(a.get("distance_cm"), f"#{i} move_ee.distance_cm")
                    if distance < 0:
                        raise ValidationError(f"#{i} move_ee.distance_cm 不能为负")
                    if distance > MAX_EE_MOVE_CM:
                        raise ValidationError(
                            f"#{i} move_ee: distance_cm={distance:g} 超过单次上限 {MAX_EE_MOVE_CM:g} 厘米，请拆成几次小移动")
                    what = f"{DIRECTION_LABELS.get(direction, direction)} {distance:g} 厘米"
                    path = kin.plan_ee_move(sim, direction, distance, cfg.limits)
                else:
                    pos = a.get("position_cm")
                    if not (isinstance(pos, (list, tuple)) and len(pos) == 3):
                        raise ValidationError(f"#{i} move_ee_to 需要字段 position_cm = [x, y, z]")
                    path = kin.plan_ee_to(sim, pos, cfg.limits)
                    what = f"移动到 {[round(float(v), 1) for v in pos]} 厘米"
                    if path.requested_cm > MAX_EE_TO_CM:
                        raise ValidationError(
                            f"#{i} move_ee_to: 目标离当前夹爪 {path.requested_cm:.1f} 厘米，超过单次上限 "
                            f"{MAX_EE_TO_CM:g} 厘米，请分几步走")
            except KinematicsError as e:
                raise ValidationError(f"#{i} {t} 换算失败：{e}")
            executed_cm = path.requested_cm
            if not path.complete:
                reach = path.reached_cm
                hint = ""
                if t == "move_ee" and direction in ("forward", "down") and path.start_cm[2] < 8:
                    hint = "；夹爪离桌面很近时，可先 move_ee up 3-5 厘米再向前/向下"
                partial_ok = (t == "move_ee" and reach >= 1.0
                              and reach >= PARTIAL_MIN_FRACTION * path.requested_cm)
                if not partial_ok:
                    raise ValidationError(
                        f"#{i} {t} {what} 做不到：沿这条直线最多只能走约 {reach:.1f} 厘米"
                        f"（{path.reason or '不可达'}）{hint}")
                plan.warnings.append(
                    f"#{i} {what} 只能走到约 {reach:.1f} 厘米（{path.reason}），已按 {reach:.1f} 厘米执行")
                executed_cm = reach
            if path.final_error_cm > EE_POS_TOL_CM:
                raise ValidationError(
                    f"#{i} {t} {what}：逆运动学误差 {path.final_error_cm * 10:.1f} 毫米，超过 {EE_POS_TOL_CM * 10:g} 毫米，已拒绝")
            segs = _split_ee_path(kin, path, cfg, i)
            for wp in segs:  # 再保险：每个子目标都在软限位内（起点在外的只能保持/往里）
                for j in ARM_JOINTS:
                    lo, hi = limits[j]
                    if not (lo - 0.01 <= wp[j] <= hi + 0.01):
                        raise ValidationError(
                            f"#{i} {t}: 目标关节 {j}={wp[j]:.1f}° 超出软限位 [{lo:.1f},{hi:.1f}]，请减小距离或换方向")
            waypoints = []
            prev = dict(sim)
            d_in = a.get("duration_s")
            mins, nominal = [], []
            for wp in segs:
                tg = {j: round(float(wp[j]), 2) for j in JOINTS}
                tg["gripper"] = sim["gripper"]
                md = max(abs(tg[j] - prev[j]) for j in ARM_JOINTS)
                mins.append(max(EE_SEG_MIN_S, md / cfg.max_speed_deg_s))
                nominal.append(md)
                waypoints.append({"target": tg})
                prev = tg
            if not waypoints:
                waypoints = [{"target": {j: round(sim[j], 2) for j in JOINTS}}]
                mins, nominal = [cfg.min_duration_s], [0.0]
            total_min = max(cfg.min_duration_s, sum(mins))
            if d_in is None:
                durs = [max(m, md / cfg.default_speed_deg_s) for m, md in zip(mins, nominal)]
            else:
                want = _num(d_in, f"#{i} duration_s")
                tot_nom = sum(nominal)
                share = [want * (md / tot_nom if tot_nom > 0 else 1 / len(nominal)) for md in nominal]
                durs = [max(m, s) for m, s in zip(mins, share)]
                if want < total_min - 1e-6:
                    plan.warnings.append(f"#{i} duration {want:.1f}s 太快，拉长到 {sum(durs):.1f}s")
            if sum(durs) < cfg.min_duration_s:
                durs = [d * cfg.min_duration_s / max(sum(durs), 1e-6) for d in durs]
            for wp, d_k in zip(waypoints, durs):
                wp["duration_s"] = round(d_k, 2)
            dur = round(sum(wp["duration_s"] for wp in waypoints), 2)
            tgt = dict(waypoints[-1]["target"])
            act = {"type": t, "target": tgt, "duration_s": dur,
                   "ee_from": [round(float(v), 2) for v in path.start_cm],
                   "ee_to": list(path.end_cm),
                   "segments": len(waypoints)}
            if len(waypoints) > 1:
                act["waypoints"] = waypoints
            if t == "move_ee":
                act["direction"] = direction
                act["distance_cm"] = round(executed_cm, 2)
                if not path.complete:
                    act["requested_distance_cm"] = distance
            else:
                act["position_cm"] = [round(float(v), 2) for v in path.target_cm]
        elif t == "wait":
            s = _num(a.get("seconds"), f"#{i} wait.seconds")
            if s < 0:
                raise ValidationError(f"#{i} wait.seconds 不能为负")
            if s > cfg.max_wait_s:
                plan.warnings.append(f"#{i} wait {s:g}s 超过上限，截断到 {cfg.max_wait_s:g}s")
                s = cfg.max_wait_s
            act = {"type": t, "seconds": s}
            dur = s
            tgt = sim
        else:  # return_to_start
            tgt = {j: float(start_pose[j]) for j in JOINTS}
            max_d = max(abs(tgt[j] - sim[j]) for j in JOINTS)
            min_dur = max(cfg.min_duration_s, max_d / cfg.max_speed_deg_s)
            d_in = a.get("duration_s")
            dur = max(min_dur, max_d / cfg.default_speed_deg_s) if d_in is None else max(min_dur, _num(d_in, f"#{i} duration_s"))
            dur = round(dur, 2)
            act = {"type": t, "target": tgt, "duration_s": dur}
        sim = {j: float(tgt[j]) for j in JOINTS} if t != "wait" else sim
        total += dur
        plan.actions.append(act)

    if total > cfg.max_plan_duration_s:
        raise ValidationError(f"计划总时长 {total:.0f}s 超过上限 {cfg.max_plan_duration_s:g}s，已拒绝")
    plan.total_duration_s = round(total, 2)
    return plan


def describe_plan(plan: Plan, state: dict) -> str:
    lines = []
    sim = dict(state)
    for i, a in enumerate(plan.actions, 1):
        t = a["type"]
        if t == "wait":
            lines.append(f"  {i}. wait {a['seconds']:g}s")
            continue
        if t == "move_ee":
            from harness.kinematics import DIRECTION_LABELS
            d = a.get("direction", "?")
            lab = DIRECTION_LABELS.get(d, d)
            notes = []
            if "requested_distance_cm" in a:
                notes.append(f"原请求 {a['requested_distance_cm']:g} 厘米")
            if a.get("segments", 1) > 1:
                notes.append(f"分 {a['segments']} 段")
            seg = f"（{'，'.join(notes)}）" if notes else ""
            lines.append(f"  {i}. {lab} {round(a['distance_cm'], 1):g} 厘米{seg}  "
                         f"夹爪 {a['ee_from']} → {a['ee_to']}  用时 {a['duration_s']:g}s")
            sim = dict(a["target"])
            continue
        if t == "move_ee_to":
            seg = f"（分 {a['segments']} 段）" if a.get("segments", 1) > 1 else ""
            lines.append(f"  {i}. 移动到 {a['position_cm']} 厘米{seg}  "
                         f"夹爪 {a['ee_from']} → {a['ee_to']}  用时 {a['duration_s']:g}s")
            sim = dict(a["target"])
            continue
        diffs = {j: round(a["target"][j] - sim[j], 1) for j in JOINTS if abs(a["target"][j] - sim[j]) > 0.05}
        lines.append(f"  {i}. {t:<15} 变化(度) {diffs or '无'}  用时 {a['duration_s']:g}s")
        sim = dict(a["target"])
    return "\n".join(lines) or "  (无动作)"
