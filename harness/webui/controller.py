"""前端的核心控制逻辑：复用命令行版的 robot / llm_client / validator / protocol，不复制逻辑。

线程模型：
- HTTP 线程只做"下指令"（提交任务）、查询状态、按停止。
- 所有会让机械臂动的操作（执行计划、回起点、切换模式时断开）都在唯一的 worker 线程里串行执行，
  所以同一时刻最多只有一个动作在跑。
- 关节状态读取：worker 空闲时由 HTTP 线程读；worker 忙时返回缓存值，避免和运动线程同时访问串口。
"""
from __future__ import annotations

import copy
import os
import queue
import threading
import time
import uuid

from harness import api_settings
from harness.camera import (
    CameraError,
    camera_device,
    camera_enabled_from_env,
    cameras_payload,
    match_listed_camera,
    opencv_source,
    persist_camera_settings,
)
from harness.config import JOINTS, HarnessConfig
from harness.hand_eye import (
    HandEyeError,
    calibration_status,
    get_calibration,
    import_calibration,
    jpeg_size,
    reset_calibration,
)
from harness.kinematics import get_kinematics
from harness.nine_point import (
    DEFAULT_COLS,
    DEFAULT_ROWS,
    NinePointError,
    calibration_payload,
    detect_circle_grid,
    draw_overlay,
    solve_homography,
)
from harness.llm_client import LLMClient, LLMError, load_dotenv
from harness.main import log_event
from harness.mock_llm import MockLLM
from harness.paths import default_serial_port, ensure_user_dirs
from harness.protocol import build_request, build_system_prompt, ee_position_cm, request_to_text
from harness.robot import MockRobot
from harness.validator import ValidationError, validate_plan
from harness.kinematics import DIRECTION_LABELS

JOINT_LABELS = {
    "shoulder_pan": "底座旋转",
    "shoulder_lift": "大臂",
    "elbow_flex": "肘",
    "wrist_flex": "腕俯仰",
    "wrist_roll": "腕旋转",
    "gripper": "夹爪",
}
TYPE_LABELS = {
    "move_relative": "相对移动",
    "move_absolute": "绝对移动",
    "move_ee": "方向移动",
    "move_ee_to": "移动到目标点",
    "move_to_xyz": "移动到坐标",
    "move_to_pixel": "移到像素目标",
    "gripper": "夹爪",
    "wait": "等待",
    "return_to_start": "回到起点",
}


class ApiError(Exception):
    def __init__(self, msg: str, code: int = 409):
        super().__init__(msg)
        self.code = code


def _sleep_check(seconds: float, stop: threading.Event):
    end = time.monotonic() + seconds
    while not stop.is_set():
        left = end - time.monotonic()
        if left <= 0:
            return
        time.sleep(min(0.03, left))


class Controller:
    def __init__(self, port=None, robot_id="my_follower", mock_llm=False,
                 max_step=None, camera_enabled: bool | None = None, camera_device_: str | None = None,
                 return_on_exit=True, realtime_mock=True):
        ensure_user_dirs()
        load_dotenv()
        self.port = port or default_serial_port()
        self.robot_id = robot_id
        self.mock_llm = mock_llm
        self.return_on_exit = return_on_exit
        self.realtime_mock = realtime_mock
        self.cfg = HarnessConfig.build(port=self.port, robot_id=robot_id)
        if max_step:
            self.cfg.max_step_deg = max_step

        self.llm_error = None
        try:
            self.llm = MockLLM() if mock_llm else LLMClient()
        except LLMError as e:
            self.llm = None
            self.llm_error = str(e)

        if camera_enabled is None:
            camera_enabled = camera_enabled_from_env()
        self.camera_enabled = bool(camera_enabled)
        from harness.webui.camera_stream import CameraStream
        self.camera = CameraStream(camera_device_ or camera_device())

        self.lock = threading.RLock()
        self.mode = "mock"
        self.robot = self._make_robot("mock")
        self.robot.connect()
        self._cached_state = self.robot.get_state()
        self._cached_t = time.time()

        self.busy: str | None = None        # None / "thinking" / "executing" / "homing" / "switching"
        self.stop_flag = threading.Event()  # 停止按钮 / 退出
        self.pending: dict | None = None    # 等待用户确认的计划
        self.messages: list[dict] = []
        self.progress: dict | None = None
        self._plan_seq = 0
        self._msg_seq = 0
        self.closing = False
        self._calib = self._empty_calib_session()

        self.jobs: queue.Queue = queue.Queue()
        self.worker = threading.Thread(target=self._worker, name="robot-worker", daemon=True)
        self.worker.start()

        self._add_msg("system", "控制台已启动，当前是【模拟机械臂】模式，不会连接真机。输入中文指令试试，例如“把手臂稍微抬起来一点”。")
        if self.camera_enabled:
            self.camera.start()

    # ------------------------------------------------------------------ 工具
    def _make_robot(self, mode: str):
        if mode == "mock":
            return MockRobot(self.cfg, fast=not self.realtime_mock)
        # Lazy import: simulated console must not require lerobot/torch.
        from harness.robot import SO101Robot
        return SO101Robot(self.cfg)

    def _add_msg(self, role: str, text: str, **extra):
        with self.lock:
            self._msg_seq += 1
            m = {"id": self._msg_seq, "role": role, "text": text,
                 "time": time.strftime("%H:%M:%S"), **extra}
            self.messages.append(m)
            if len(self.messages) > 300:
                self.messages = self.messages[-300:]
            return m

    def _llm_name(self) -> str:
        if self.llm is None:
            return "未配置"
        return getattr(self.llm, "model", "?")

    # ------------------------------------------------------------------ worker
    def _worker(self):
        while True:
            job = self.jobs.get()
            if job is None:
                return
            kind = job[0]
            try:
                if kind == "think":
                    self._do_think(job[1])
                elif kind == "execute":
                    self._do_execute(job[1])
                elif kind == "home":
                    self._do_home()
                elif kind == "switch":
                    self._do_switch(job[1])
            except Exception as e:  # noqa: BLE001
                self._add_msg("error", f"内部错误：{e}")
            finally:
                with self.lock:
                    self.busy = None
                    self.progress = None
                self._refresh_state_cache()

    def _refresh_state_cache(self):
        try:
            st = self.robot.get_state()
            with self.lock:
                self._cached_state = st
                self._cached_t = time.time()
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------------ 指令 -> 计划
    def submit_instruction(self, text: str):
        text = (text or "").strip()
        if not text:
            raise ApiError("指令为空", 400)
        if self.llm is None:
            raise ApiError(f"LLM 未配置：{self.llm_error}", 503)
        with self.lock:
            if self.closing:
                raise ApiError("控制台正在关闭")
            if self.busy:
                raise ApiError(f"正在{self._busy_label()}，请稍候")
            if not getattr(self.robot, "torque_enabled", True):
                raise ApiError("当前已释放力矩，请先点“恢复力矩”再发送指令")
            if self.pending:
                self._add_msg("system", "上一个计划未执行，已被新指令取代。")
                self.pending = None
            self.busy = "thinking"
            self.stop_flag.clear()
        self._add_msg("user", text)
        self.jobs.put(("think", text))

    def _busy_label(self):
        return {"thinking": "等待大模型回复", "executing": "执行动作", "homing": "回起点",
                "switching": "切换模式"}.get(self.busy, "忙")

    def _do_think(self, text: str):
        robot = self.robot
        state = robot.get_state()
        image = None
        image_note = None
        image_size = None
        if self.camera_enabled:
            try:
                image = self.camera.latest_b64()
                image_size = self.camera.latest_size()
                if image_size is None and image:
                    import base64
                    image_size = jpeg_size(base64.b64decode(image))
            except CameraError as e:
                image_note = f"摄像头：{e}（本次不带图像）"
        if image_note:
            self._add_msg("system", image_note)
        req = build_request(text, state, robot.start_pose, self.cfg, image, image_size)
        rec = {"source": "webui", "instruction": text, "request": req,
               "image_bytes": len(image) if image else 0, "dry_run": self.mode == "mock"}
        try:
            raw = self.llm.chat(build_system_prompt(req), request_to_text(req), image)
        except LLMError as e:
            self._add_msg("error", f"大模型请求失败：{e}")
            log_event({**rec, "error": f"llm: {e}"})
            return
        rec["raw_response"] = raw
        try:
            plan = validate_plan(raw, self.cfg, state, robot.start_pose, image_size=image_size)
        except ValidationError as e:
            self._add_msg("error", f"大模型回复不合法，已拒绝：{e}")
            log_event({**rec, "error": f"validation: {e}"})
            return
        rec.update(reply=plan.reply, actions=plan.actions, warnings=plan.warnings)
        self._add_msg("assistant", plan.reply or "（无文字回复）", with_image=bool(image))
        if plan.actions and self.stop_flag.is_set():
            self._add_msg("warn", "等待回复期间按了停止：这个计划已丢弃，不会执行。")
            log_event({**rec, "executed": False, "cancelled": True, "by": "stop"})
            return
        if not plan.actions:
            log_event({**rec, "executed": False})
            return
        with self.lock:
            self._plan_seq += 1
            self.pending = {
                "id": f"p{self._plan_seq}-{uuid.uuid4().hex[:6]}",
                "plan": plan,
                "state": state,
                "steps": self._steps(plan, state),
                "rec": rec,
            }

    def _steps(self, plan, state) -> list[dict]:
        steps = []
        sim = dict(state)
        for i, a in enumerate(plan.actions, 1):
            t = a["type"]
            if t == "wait":
                steps.append({"index": i, "type": t, "label": TYPE_LABELS[t],
                              "changes": [], "duration_s": a["seconds"]})
                continue
            changes = []
            for j in JOINTS:
                d = round(a["target"][j] - sim[j], 1)
                if abs(d) > 0.05:
                    unit = "" if j == "gripper" else "°"
                    changes.append({"joint": j, "label": JOINT_LABELS[j], "delta": d,
                                    "from": round(sim[j], 1), "to": round(a["target"][j], 1), "unit": unit})
            step = {"index": i, "type": t, "label": TYPE_LABELS.get(t, t),
                    "changes": changes, "duration_s": a["duration_s"]}
            if t == "move_ee":
                d = a.get("direction", "?")
                notes = []
                if "requested_distance_cm" in a:
                    notes.append(f"原请求 {a['requested_distance_cm']:g} 厘米，只能走这么远")
                if a.get("segments", 1) > 1:
                    notes.append(f"分 {a['segments']} 段")
                seg = f"（{'，'.join(notes)}）" if notes else ""
                step["label"] = f"{DIRECTION_LABELS.get(d, d)} {round(a['distance_cm'], 1):g} 厘米{seg}"
                step["summary"] = f"夹爪 {a['ee_from']} → {a['ee_to']} 厘米"
            elif t == "move_ee_to":
                seg = f"（分 {a['segments']} 段）" if a.get("segments", 1) > 1 else ""
                step["label"] = f"移动到 {a['position_cm']} 厘米{seg}"
                step["summary"] = f"夹爪 {a['ee_from']} → {a['ee_to']} 厘米"
            elif t == "move_to_xyz":
                seg = f"（分 {a['segments']} 段）" if a.get("segments", 1) > 1 else ""
                step["label"] = f"移动到 ({a.get('x_cm')}, {a.get('y_cm')}, {a.get('z_cm')}) 厘米{seg}"
                step["summary"] = f"夹爪 {a['ee_from']} → {a['ee_to']} 厘米"
            elif t == "move_to_pixel":
                seg = f"（分 {a['segments']} 段）" if a.get("segments", 1) > 1 else ""
                step["label"] = f"移到像素 ({a.get('u')}, {a.get('v')}){seg}"
                step["summary"] = (
                    f"桌面 ({a.get('x_cm')}, {a.get('y_cm')}, {a.get('z_cm')}) 厘米 · "
                    f"夹爪 {a['ee_from']} → {a['ee_to']}"
                )
            steps.append(step)
            sim = dict(a["target"])
        return steps

    # ------------------------------------------------------------------ 执行 / 取消
    def execute_pending(self, plan_id: str):
        with self.lock:
            if self.closing:
                raise ApiError("控制台正在关闭")
            if not self.pending or self.pending["id"] != plan_id:
                raise ApiError("这个计划已经失效（可能已被取消或取代）")
            if self.busy:
                raise ApiError(f"正在{self._busy_label()}，请稍候")
            if not getattr(self.robot, "torque_enabled", True):
                raise ApiError("当前已释放力矩，请先点“恢复力矩”再执行")
            p = self.pending
            self.pending = None
            self.busy = "executing"
            self.stop_flag.clear()
            self.robot.stop_requested = False
        self.jobs.put(("execute", p))

    def cancel_pending(self, plan_id: str | None = None):
        with self.lock:
            if not self.pending:
                raise ApiError("当前没有待确认的计划")
            if plan_id and self.pending["id"] != plan_id:
                raise ApiError("这个计划已经失效")
            p = self.pending
            self.pending = None
        self._add_msg("system", "已取消，机械臂不动。")
        log_event({**p["rec"], "executed": False, "cancelled": True})

    def _do_execute(self, p: dict):
        plan = p["plan"]
        robot = self.robot
        status = "ok"
        done = 0
        n = len(plan.actions)
        self._add_msg("system", f"开始执行计划（共 {n} 个动作）" + ("【模拟】" if self.mode == "mock" else "【真机】"))
        for i, a in enumerate(plan.actions, 1):
            if self.stop_flag.is_set():
                status = "interrupted"
                break
            with self.lock:
                self.progress = {"current": i, "total": n, "label": TYPE_LABELS.get(a["type"], a["type"])}
            if a["type"] == "wait":
                _sleep_check(a["seconds"], self.stop_flag)
            else:
                robot.execute_action(a)
            if self.stop_flag.is_set() or robot.stop_requested:
                status = "interrupted"
                done = i
                break
            done = i
        robot.stop_requested = False
        self._refresh_state_cache()
        final = self._cached_state
        if status == "interrupted":
            self._add_msg("warn", f"已停止：停在第 {done}/{n} 个动作，保持当前位置。")
        else:
            self._add_msg("system", "计划执行完毕。当前状态：" + self._fmt_state(final))
        log_event({**p["rec"], "executed": True, "status": status, "final_state": final})

    @staticmethod
    def _fmt_state(st: dict) -> str:
        return "，".join(f"{JOINT_LABELS[j]} {st[j]:g}" for j in JOINTS if j in st)

    # ------------------------------------------------------------------ 停止（等价 Ctrl-C）
    def stop(self):
        with self.lock:
            was_busy = self.busy
            had_pending = self.pending is not None
            self.stop_flag.set()
            self.robot.stop_requested = True
            if self.pending:
                p = self.pending
                self.pending = None
            else:
                p = None
        if p:
            log_event({**p["rec"], "executed": False, "cancelled": True, "by": "stop"})
        if was_busy in ("executing", "homing"):
            self._add_msg("warn", "收到停止：正在停止当前动作，随后保持当前位置。")
        elif had_pending:
            self._add_msg("system", "已停止：待确认的计划已取消。")
        elif was_busy == "thinking":
            self._add_msg("system", "已停止：大模型回复后不会执行。")
        return {"busy": was_busy}

    # ------------------------------------------------------------------ 回起点
    def home(self):
        with self.lock:
            if self.closing:
                raise ApiError("控制台正在关闭")
            if self.busy:
                raise ApiError(f"正在{self._busy_label()}，请稍候")
            if not getattr(self.robot, "torque_enabled", True):
                raise ApiError("当前已释放力矩，请先点“恢复力矩”再回起点")
            self.busy = "homing"
            self.stop_flag.clear()
            self.robot.stop_requested = False
        self.jobs.put(("home",))

    def _do_home(self):
        self._add_msg("system", "正在回到起点…")
        self.robot.return_to_start(4.0)
        self._refresh_state_cache()
        if self.stop_flag.is_set() or self.robot.stop_requested:
            self.robot.stop_requested = False
            self._add_msg("warn", "回起点被停止，保持当前位置。")
        else:
            self._add_msg("system", "已回到起点。")

    # ------------------------------------------------------------------ 模式切换
    def switch_mode(self, mode: str, confirm: bool = False):
        if mode not in ("mock", "real"):
            raise ApiError("未知模式", 400)
        if mode == "real" and not confirm:
            raise ApiError("切换到真机需要确认", 400)
        with self.lock:
            if self.closing:
                raise ApiError("控制台正在关闭")
            if self.busy:
                raise ApiError(f"正在{self._busy_label()}，请稍候")
            if mode == self.mode:
                return
            if self.pending:
                self.pending = None
                self._add_msg("system", "切换模式：待确认的计划已取消。")
            self.busy = "switching"
        self.jobs.put(("switch", mode))

    def _safe_disconnect(self, robot, mode):
        """断开前：真机若离起点 >2°，先回起点（与命令行版退出逻辑一致，断开会卸力）。"""
        try:
            if hasattr(robot, "set_torque") and not getattr(robot, "torque_enabled", True):
                robot.set_torque(True)
        except Exception as e:  # noqa: BLE001
            self._add_msg("warn", f"断开前恢复力矩失败：{e}")
        try:
            if self.return_on_exit and mode == "real" and robot.distance_from_start() > 2.0:
                self._add_msg("system", "断开真机前先回到起点（断开会卸力，避免手臂掉落）…")
                robot.stop_requested = False
                robot.return_to_start(5.0)
                time.sleep(0.5)
        except Exception as e:  # noqa: BLE001
            self._add_msg("warn", f"回起点失败：{e}")
        try:
            robot.disconnect()
        except Exception as e:  # noqa: BLE001
            self._add_msg("warn", f"断开失败：{e}")

    def _do_switch(self, mode: str):
        old_robot, old_mode = self.robot, self.mode
        if mode == "real":
            self._add_msg("system", f"正在连接真机 {self.port} …")
        new_robot = self._make_robot(mode)
        try:
            new_robot.connect()
        except Exception as e:  # noqa: BLE001
            self._add_msg("error", f"连接真机失败：{e}。仍保持模拟模式。")
            return
        self._safe_disconnect(old_robot, old_mode)
        with self.lock:
            self.robot = new_robot
            self.mode = mode
        self._refresh_state_cache()
        if mode == "real":
            self._add_msg("warn", "已切换到【真机】模式：执行计划会让机械臂真的动。确认周围无人、手放在电源旁。")
        else:
            self._add_msg("system", "已切换到【模拟机械臂】模式。")

    # ------------------------------------------------------------------ 大模型 API 设置
    def llm_settings(self) -> dict:
        d = api_settings.public_config()
        d["mock_llm"] = self.mock_llm
        return d

    def save_llm_settings(self, body: dict) -> dict:
        try:
            pub = api_settings.save_config(body)
        except api_settings.SettingsError as e:
            raise ApiError(str(e), 400) from e
        note = self._reload_llm()
        self._add_msg("system", f"API 设置已保存：接口 {pub['base_url']}，模型 {pub['model']}。{note}")
        pub["mock_llm"] = self.mock_llm
        pub["note"] = note
        return pub

    def test_llm_settings(self, body: dict) -> dict:
        try:
            return api_settings.test_connection(body)
        except api_settings.SettingsError as e:
            raise ApiError(str(e), 400) from e

    def _reload_llm(self) -> str:
        """用当前环境变量重建 LLM 客户端，下一条指令就用新配置。保留对话历史。"""
        if self.mock_llm:
            return "（当前用的是假模型 --mock-llm，新配置在下次不用假模型启动时生效。）"
        old = self.llm
        try:
            new = LLMClient()
        except LLMError as e:
            with self.lock:
                self.llm = None
                self.llm_error = str(e)
            return f"但新配置不可用：{e}"
        if old is not None and hasattr(old, "history"):
            new.history = list(old.history)
        with self.lock:
            self.llm = new
            self.llm_error = None
        return "下一条指令就会用新配置，不用重启。"

    # ------------------------------------------------------------------ 摄像头开关 / 选择
    def list_cameras(self) -> dict:
        payload = cameras_payload()
        payload["enabled"] = self.camera_enabled
        payload["device"] = str(self.camera.device)
        matched = match_listed_camera(self.camera.device, payload["cameras"])
        payload["selected"] = matched["id"] if matched else str(self.camera.device)
        return payload

    def select_camera(self, device: str):
        device = "" if device is None else str(device).strip()
        if not device:
            raise ApiError("请选择摄像头", 400)
        try:
            opencv_source(device)
        except CameraError as e:
            raise ApiError(str(e), 400) from e
        try:
            persist_camera_settings(device=device)
        except Exception as e:  # noqa: BLE001
            raise ApiError(f"保存摄像头设置失败：{e}", 500) from e
        self.camera.switch_device(device)
        matched = match_listed_camera(device)
        label = matched["label"] if matched else device
        self._add_msg("system", f"已切换摄像头：{label}")

    def set_camera(self, enabled: bool):
        enabled = bool(enabled)
        self.camera_enabled = enabled
        try:
            persist_camera_settings(enabled=enabled)
        except Exception as e:  # noqa: BLE001
            raise ApiError(f"保存摄像头开关失败：{e}", 500) from e
        if enabled:
            self.camera.start()
        else:
            self.camera.stop()

    # ------------------------------------------------------------------ 手眼标定
    def hand_eye_status(self) -> dict:
        st = calibration_status()
        size = self.camera.latest_size() if self.camera_enabled else None
        st["live_width"] = None if not size else size[0]
        st["live_height"] = None if not size else size[1]
        st["torque"] = self.torque_status()
        return st

    def import_hand_eye(self, body: dict) -> dict:
        payload = body.get("text")
        if payload is None:
            payload = body.get("calibration", body)
        try:
            cal = import_calibration(payload)
        except HandEyeError as e:
            raise ApiError(str(e), 400) from e
        st = cal.public_status()
        rms = st.get("reprojection_error_mm")
        self._add_msg("system", f"已更新九点手眼标定：{st.get('resolution')}，RMS {rms} mm。")
        return {"ok": True, **self.hand_eye_status()}

    def test_hand_eye(self, body: dict) -> dict:
        from harness.hand_eye import get_calibration
        cal = get_calibration()
        if cal is None:
            raise ApiError(calibration_status().get("error") or "尚未标定", 400)
        try:
            u = float(body.get("u"))
            v = float(body.get("v"))
        except (TypeError, ValueError) as e:
            raise ApiError("请提供数字像素 u、v", 400) from e
        size = None
        if body.get("width") and body.get("height"):
            size = (int(body["width"]), int(body["height"]))
        elif self.camera_enabled:
            size = self.camera.latest_size()
        try:
            x_mm, y_mm = cal.pixel_to_platform(u, v, size)
            x_cm, y_cm = cal.pixel_to_xy_cm(u, v, size)
        except HandEyeError as e:
            raise ApiError(str(e), 400) from e
        return {
            "ok": True,
            "u": u, "v": v,
            "x_mm": round(x_mm, 2), "y_mm": round(y_mm, 2),
            "x_cm": round(x_cm, 2), "y_cm": round(y_cm, 2),
            "frame_size": None if not size else {"width": size[0], "height": size[1]},
            "calibration": cal.public_status(),
        }

    # ------------------------------------------------------------------ 内置九点标定
    @staticmethod
    def _empty_calib_session() -> dict:
        return {
            "frame": None,
            "jpeg": None,
            "width": None,
            "height": None,
            "cols": DEFAULT_COLS,
            "rows": DEFAULT_ROWS,
            "grid_points": [],
            "image_points": [None] * 9,
            "platform_points": [None] * 9,
            "detect": None,
            "solve": None,
        }

    def _calib_public(self) -> dict:
        s = self._calib
        return {
            "ok": True,
            "captured": s["frame"] is not None,
            "width": s["width"],
            "height": s["height"],
            "cols": s["cols"],
            "rows": s["rows"],
            "grid_points": s["grid_points"],
            "image_points": s["image_points"],
            "platform_points": s["platform_points"],
            "detect": s["detect"],
            "solve": s["solve"],
            "fk": self.live_fk_mm(),
            "torque": self.torque_status(),
            "hand_eye": self.hand_eye_status(),
        }

    def live_fk_mm(self) -> dict:
        try:
            if time.time() - self._cached_t > 0.15:
                self._refresh_state_cache()
            with self.lock:
                st = dict(self._cached_state)
            kin = get_kinematics()
            if kin is None:
                return {"ok": False, "error": "运动学不可用", "x_mm": None, "y_mm": None, "z_mm": None}
            x_cm, y_cm, z_cm = kin.forward(st)
            return {
                "ok": True,
                "x_cm": round(float(x_cm), 2),
                "y_cm": round(float(y_cm), 2),
                "z_cm": round(float(z_cm), 2),
                "x_mm": round(float(x_cm) * 10.0, 2),
                "y_mm": round(float(y_cm) * 10.0, 2),
                "z_mm": round(float(z_cm) * 10.0, 2),
            }
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "error": str(e), "x_mm": None, "y_mm": None, "z_mm": None}

    def torque_status(self) -> dict:
        robot = self.robot
        try:
            if hasattr(robot, "torque_status"):
                st = robot.torque_status()
            else:
                st = {"supported": False, "enabled": True, "mock": self.mode == "mock", "connected": True}
        except Exception as e:  # noqa: BLE001
            st = {"supported": False, "enabled": True, "mock": self.mode == "mock",
                  "connected": False, "error": str(e)}
        st["mode"] = self.mode
        return st

    def set_torque(self, enabled: bool) -> dict:
        enabled = bool(enabled)
        with self.lock:
            if self.closing:
                raise ApiError("控制台正在关闭")
            if self.busy:
                raise ApiError(f"正在{self._busy_label()}，请稍候再切换力矩")
        robot = self.robot
        if not hasattr(robot, "set_torque"):
            raise ApiError("当前机械臂不支持力矩开关", 400)
        try:
            st = robot.set_torque(enabled)
        except Exception as e:  # noqa: BLE001
            raise ApiError(f"切换力矩失败：{e}", 400) from e
        self._refresh_state_cache()
        if enabled:
            self._add_msg("system", "已恢复力矩，机械臂会保持当前位置。")
        else:
            self._add_msg("warn", "已释放力矩：可以轻轻搬动机械臂去触碰标定点。完成后请恢复力矩。")
        return {"ok": True, "torque": {**st, "mode": self.mode}, "fk": self.live_fk_mm()}

    def capture_calibration_frame(self) -> dict:
        if not self.camera_enabled:
            raise ApiError("请先打开摄像头，再采集标定图像", 400)
        frame = self.camera.latest_frame()
        jpeg, _ = self.camera.latest_jpeg()
        if frame is None:
            raise ApiError("摄像头还没有画面，请确认设备已打开", 400)
        h, w = int(frame.shape[0]), int(frame.shape[1])
        if jpeg is None:
            import cv2
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not ok:
                raise ApiError("无法编码标定图像", 500)
            jpeg = buf.tobytes()
        with self.lock:
            self._calib = self._empty_calib_session()
            self._calib["frame"] = frame
            self._calib["jpeg"] = jpeg
            self._calib["width"] = w
            self._calib["height"] = h
        return self._calib_public()

    def detect_calibration_grid(self, body: dict) -> dict:
        cols = body.get("cols", self._calib.get("cols") or DEFAULT_COLS)
        rows = body.get("rows", self._calib.get("rows") or DEFAULT_ROWS)
        try_swap = bool(body.get("try_swap", True))
        frame = self._calib.get("frame")
        if frame is None:
            self.capture_calibration_frame()
            frame = self._calib.get("frame")
        try:
            result = detect_circle_grid(frame, cols=cols, rows=rows, try_swap=try_swap)
        except NinePointError as e:
            raise ApiError(str(e), 400) from e
        with self.lock:
            self._calib["cols"] = result["cols"]
            self._calib["rows"] = result["rows"]
            self._calib["grid_points"] = result["grid_points"]
            self._calib["image_points"] = [list(p) for p in result["image_points"]]
            self._calib["detect"] = {
                "cols": result["cols"],
                "rows": result["rows"],
                "swapped": result["swapped"],
                "n_grid": len(result["grid_points"]),
            }
            self._calib["solve"] = None
        return self._calib_public()

    def update_calibration_points(self, body: dict) -> dict:
        image_points = body.get("image_points")
        platform_points = body.get("platform_points")
        with self.lock:
            if image_points is not None:
                if not isinstance(image_points, list) or len(image_points) != 9:
                    raise ApiError("image_points 必须是 9 个像素点", 400)
                cleaned = []
                for i, p in enumerate(image_points):
                    if p is None:
                        cleaned.append(None)
                        continue
                    try:
                        cleaned.append([float(p[0]), float(p[1])])
                    except (TypeError, ValueError, IndexError) as e:
                        raise ApiError(f"第 {i+1} 个像素点无效", 400) from e
                self._calib["image_points"] = cleaned
            if platform_points is not None:
                if not isinstance(platform_points, list) or len(platform_points) != 9:
                    raise ApiError("platform_points 必须是 9 个平台点", 400)
                cleaned = []
                for i, p in enumerate(platform_points):
                    if p is None:
                        cleaned.append(None)
                        continue
                    try:
                        cleaned.append([float(p[0]), float(p[1])])
                    except (TypeError, ValueError, IndexError) as e:
                        raise ApiError(f"第 {i+1} 个平台点无效", 400) from e
                self._calib["platform_points"] = cleaned
            if body.get("cols") is not None:
                self._calib["cols"] = int(body["cols"])
            if body.get("rows") is not None:
                self._calib["rows"] = int(body["rows"])
            self._calib["solve"] = None
        return self._calib_public()

    def capture_calibration_pose(self, body: dict) -> dict:
        try:
            index = int(body.get("index"))
        except (TypeError, ValueError) as e:
            raise ApiError("请提供点编号 1–9", 400) from e
        if index < 1 or index > 9:
            raise ApiError("点编号必须是 1–9", 400)
        fk = self.live_fk_mm()
        if not fk.get("ok"):
            raise ApiError(fk.get("error") or "无法读取末端位置", 400)
        with self.lock:
            pts = list(self._calib["platform_points"])
            pts[index - 1] = [float(fk["x_mm"]), float(fk["y_mm"])]
            self._calib["platform_points"] = pts
            self._calib["solve"] = None
        out = self._calib_public()
        out["captured_index"] = index
        return out

    def _require_nine_pairs(self):
        img = self._calib.get("image_points") or []
        plat = self._calib.get("platform_points") or []
        if len(img) != 9 or any(p is None for p in img):
            raise ApiError("请先准备好 9 个像素点（自动检测或手动点击）", 400)
        if len(plat) != 9 or any(p is None for p in plat):
            raise ApiError("请为 9 个点都采集或填写平台坐标 X_mm / Y_mm", 400)
        return img, plat

    def solve_calibration(self, body: dict | None = None) -> dict:
        body = body or {}
        if body.get("image_points") is not None or body.get("platform_points") is not None:
            self.update_calibration_points(body)
        img, plat = self._require_nine_pairs()
        try:
            solved = solve_homography(img, plat)
        except NinePointError as e:
            raise ApiError(str(e), 400) from e
        with self.lock:
            self._calib["solve"] = solved
        out = self._calib_public()
        out["solve"] = solved
        return out

    def save_calibration_session(self, body: dict | None = None) -> dict:
        body = body or {}
        solved = self._calib.get("solve")
        if body.get("image_points") is not None or body.get("platform_points") is not None or solved is None:
            self.solve_calibration(body)
            solved = self._calib.get("solve")
        if not solved:
            raise ApiError("请先计算单应矩阵", 400)
        width = self._calib.get("width")
        height = self._calib.get("height")
        if not width or not height:
            cal = get_calibration()
            if cal is not None:
                width, height = cal.frame_width, cal.frame_height
        if not width or not height:
            raise ApiError("缺少标定图像尺寸，请先采集画面", 400)
        img, plat = self._require_nine_pairs()
        payload = calibration_payload(
            homography=solved["homography"],
            image_points=img,
            platform_points=plat,
            frame_width=int(width),
            frame_height=int(height),
            rms_mm=float(solved["rms_mm"]),
        )
        try:
            cal = import_calibration(payload)
        except HandEyeError as e:
            raise ApiError(str(e), 400) from e
        st = cal.public_status()
        self._add_msg("system",
                      f"已保存九点标定并立即生效：{st.get('resolution')}，RMS {st.get('reprojection_error_mm')} mm。")
        out = self._calib_public()
        out["saved"] = True
        out["hand_eye"] = self.hand_eye_status()
        return out

    def reset_hand_eye(self) -> dict:
        try:
            cal = reset_calibration()
        except HandEyeError as e:
            raise ApiError(str(e), 400) from e
        st = cal.public_status()
        self._add_msg("system", f"已恢复默认九点标定：{st.get('resolution')}，RMS {st.get('reprojection_error_mm')} mm。")
        return {"ok": True, **self.hand_eye_status()}

    def calibration_jpeg(self, overlay: bool = True) -> bytes:
        frame = self._calib.get("frame")
        jpeg = self._calib.get("jpeg")
        if frame is None or jpeg is None:
            raise ApiError("还没有采集标定图像", 404)
        if not overlay:
            return jpeg
        try:
            canvas = draw_overlay(
                frame,
                image_points=self._calib.get("image_points"),
                grid_points=self._calib.get("grid_points"),
            )
            import cv2
            ok, buf = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not ok:
                return jpeg
            return buf.tobytes()
        except Exception:  # noqa: BLE001
            return jpeg

    def calibration_session(self) -> dict:
        return self._calib_public()

    # ------------------------------------------------------------------ 状态
    def status(self) -> dict:
        with self.lock:
            busy = self.busy
            mode = self.mode
            pending = self.pending
        # robot 内部有 _io_lock，运动过程中读状态也是安全的
        if time.time() - self._cached_t > 0.15:
            self._refresh_state_cache()
        with self.lock:
            st = dict(self._cached_state)
            start = dict(self.robot.start_pose or {})
            pend = None
            if pending:
                plan = pending["plan"]
                pend = {"id": pending["id"], "steps": pending["steps"],
                        "warnings": list(plan.warnings), "total_duration_s": plan.total_duration_s,
                        "reply": plan.reply}
            msgs = copy.deepcopy(self.messages)
            progress = dict(self.progress) if self.progress else None
        return {
            "mode": mode,
            "mode_label": "模拟机械臂" if mode == "mock" else f"真机 {self.port}",
            "llm_model": self._llm_name(),
            "llm_error": self.llm_error,
            "busy": busy,
            "busy_label": self._busy_label() if busy else None,
            "closing": self.closing,
            "joints": st,
            "ee_position_cm": ee_position_cm(st),
            "hand_eye": self.hand_eye_status(),
            "torque": self.torque_status(),
            "start_pose": start,
            "joint_labels": JOINT_LABELS,
            "limits": {j: list(self.cfg.limits[j]) for j in JOINTS},
            "pending_plan": pend,
            "progress": progress,
            "messages": msgs,
            "camera_enabled": self.camera_enabled,
            "camera": self.camera.status() if self.camera_enabled else {"device": self.camera.device, "ok": False},
        }

    # ------------------------------------------------------------------ 关闭
    def shutdown(self):
        """停止动作；真机若离起点远则回起点；断开。"""
        with self.lock:
            if self.closing:
                return
            self.closing = True
            self.stop_flag.set()
            self.robot.stop_requested = True
        # 等 worker 当前任务停下（停止标志会让 goto 很快返回）
        deadline = time.time() + 15
        while self.worker.is_alive() and time.time() < deadline:
            with self.lock:
                b = self.busy
            if b in (None, "thinking"):
                break
            time.sleep(0.1)
        self.jobs.put(None)
        self.worker.join(timeout=5)
        self.robot.stop_requested = False
        try:
            if hasattr(self.robot, "set_torque") and not getattr(self.robot, "torque_enabled", True):
                self.robot.set_torque(True)
        except Exception:  # noqa: BLE001
            pass
        self._safe_disconnect(self.robot, self.mode)
        self.camera.stop()
