"""LLM 控制 SO101 从臂的 REPL。

  python -m harness.main --dry-run --mock-llm          # 全离线
  python -m harness.main --dry-run                     # 真 LLM + 模拟机械臂
  python -m harness.main --port /dev/ttyACM0 --id my_follower   # 真机（会动！）
"""
from __future__ import annotations

import argparse
import os
import json
import sys
import time
from datetime import datetime
from pathlib import Path

if __package__ in (None, ""):  # 支持 python harness/main.py
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from harness.camera import CameraError, camera_device, capture_frame_b64
from harness.config import JOINTS, HarnessConfig
from harness.llm_client import LLMClient, LLMError, load_dotenv
from harness.mock_llm import MockLLM
from harness.paths import ensure_user_dirs, log_dir
from harness.hand_eye import jpeg_size
from harness.protocol import build_request, build_system_prompt, request_to_text
from harness.robot import MockRobot, SO101Robot
from harness.validator import ValidationError, describe_plan, validate_plan


def log_event(rec: dict):
    ensure_user_dirs()
    d = log_dir()
    d.mkdir(parents=True, exist_ok=True)
    rec = {"ts": datetime.now().isoformat(timespec="seconds"), **rec}
    with open(d / f"{datetime.now():%Y%m%d}.jsonl", "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False) + "\n")


def run_plan(robot, plan, args) -> str:
    """执行计划；Ctrl-C 立即停止。返回状态字符串。"""
    try:
        for i, a in enumerate(plan.actions, 1):
            print(f"  -> 执行 {i}/{len(plan.actions)}: {a['type']}")
            robot.execute_action(a)
        return "ok"
    except KeyboardInterrupt:
        robot.stop_requested = True
        print("\n[!] 中断：已停止后续动作，保持当前位置")
        return "interrupted"
    finally:
        robot.stop_requested = False


def handle(instruction, robot, llm, cfg, args) -> None:
    state = robot.get_state()
    image = None
    image_size = None
    if args.camera:
        try:
            image = capture_frame_b64(args.camera_device)
            try:
                import base64
                image_size = jpeg_size(base64.b64decode(image))
            except Exception:  # noqa: BLE001
                image_size = None
        except CameraError as e:
            print(f"[摄像头] {e}（本次不带图像）")
    req = build_request(instruction, state, robot.start_pose, cfg, image, image_size)
    rec = {"instruction": instruction, "request": req, "image_bytes": len(image) if image else 0,
           "dry_run": args.dry_run}
    try:
        raw = llm.chat(build_system_prompt(req), request_to_text(req), image)
    except LLMError as e:
        print(f"[LLM 错误] {e}")
        log_event({**rec, "error": f"llm: {e}"})
        return
    rec["raw_response"] = raw
    try:
        plan = validate_plan(raw, cfg, state, robot.start_pose, image_size=image_size)
    except ValidationError as e:
        print(f"[拒绝] LLM 回复不合法: {e}")
        log_event({**rec, "error": f"validation: {e}"})
        return
    rec.update(reply=plan.reply, actions=plan.actions, warnings=plan.warnings)
    print(f"\nLLM: {plan.reply}")
    for w in plan.warnings:
        print(f"  [校正] {w}")
    print(describe_plan(plan, state))
    if not plan.actions:
        log_event({**rec, "executed": False})
        return
    print(f"  预计总用时 {plan.total_duration_s:g}s")
    if not args.yes:
        ans = input("执行? [y/N] ").strip().lower()
        if ans not in ("y", "yes"):
            print("已取消")
            log_event({**rec, "executed": False, "cancelled": True})
            return
    status = run_plan(robot, plan, args)
    final = robot.get_state()
    print("当前状态:", final)
    log_event({**rec, "executed": True, "status": status, "final_state": final})


def main(argv=None):
    p = argparse.ArgumentParser(description="LLM 控制 SO-ARM101")
    from harness.paths import default_serial_port
    p.add_argument("--port", default=None, help=f"真机串口（默认 {default_serial_port()}）")
    p.add_argument("--id", default="my_follower", help="校准 id")
    p.add_argument("--dry-run", action="store_true", help="用 MockRobot，不连真机")
    p.add_argument("--mock-llm", action="store_true", help="不调用 LLM，用内置固定计划")
    p.add_argument("--yes", action="store_true", help="跳过执行前确认（危险）")
    p.add_argument("--camera", action="store_true", default=None, help="启用摄像头图像（需 opencv）；.env 里 CAMERA_ENABLED=1 则默认开启")
    p.add_argument("--no-camera", dest="camera", action="store_false", help="本次不使用摄像头")
    p.add_argument("--camera-device", default=None, help="摄像头设备，默认 .env 的 CAMERA_DEVICE 或 /dev/video0")
    p.add_argument("--no-return-on-exit", action="store_true", help="退出时不自动回起点")
    p.add_argument("--max-step", type=float, default=None, help="单步最大角度(度)")
    p.add_argument("--once", metavar="TEXT", help="只执行一条指令后退出（便于测试）")
    args = p.parse_args(argv)

    from harness.paths import default_serial_port, ensure_user_dirs
    ensure_user_dirs()
    load_dotenv()
    if args.port is None:
        args.port = default_serial_port()
    if args.camera is None:
        args.camera = os.environ.get("CAMERA_ENABLED", "0").strip().lower() in ("1", "true", "yes", "on")
    if args.camera_device is None:
        args.camera_device = camera_device()
    if args.camera:
        print(f"[摄像头] 已启用：{args.camera_device}")
    cfg = HarnessConfig.build(port=args.port, robot_id=args.id)
    if args.max_step:
        cfg.max_step_deg = args.max_step
    try:
        llm = MockLLM() if args.mock_llm else LLMClient()
    except LLMError as e:
        print(f"[配置错误] {e}")
        return 2

    robot = MockRobot(cfg) if args.dry_run else SO101Robot(cfg)
    print(f"模式: {'DRY-RUN(模拟机械臂)' if args.dry_run else '真机 ' + cfg.port}  LLM: {getattr(llm, 'model', '?')}")
    if not args.dry_run:
        print("!! 真机模式：确认周围无人/障碍，手放在电源旁。")
    robot.connect()
    print("起点位姿:", robot.start_pose)
    print("软限位:", {j: cfg.limits[j] for j in JOINTS})
    try:
        if args.once is not None:
            handle(args.once, robot, llm, cfg, args)
        else:
            print("输入指令（中文/英文），quit 退出，state 查看状态，home 直接回起点。")
            while True:
                try:
                    text = input("\n> ").strip()
                except EOFError:
                    break
                if not text:
                    continue
                if text in ("quit", "exit", "q"):
                    break
                if text == "state":
                    print(robot.get_state())
                    continue
                if text == "home":
                    robot.return_to_start()
                    continue
                handle(text, robot, llm, cfg, args)
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        try:
            if not args.no_return_on_exit and not args.dry_run and robot.distance_from_start() > 2.0:
                print("退出前回到起点（断开会卸力，避免手臂掉落）...")
                robot.return_to_start(5.0)
                time.sleep(0.5)
        except Exception as e:  # noqa: BLE001
            print(f"[警告] 回起点失败: {e}")
        robot.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(main())
