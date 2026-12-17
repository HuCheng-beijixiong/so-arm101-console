"""--mock-llm：不联网，按关键词返回固定 JSON 计划，用于离线验证整条流水线。"""
from __future__ import annotations

import json


class MockLLM:
    model = "mock"

    def chat(self, system: str, user_text: str, image_b64=None) -> str:
        req = json.loads(user_text)
        ins = req["instruction"].lower()
        if any(k in ins for k in ("回", "复位", "收", "rest", "return", "start")):
            plan = {"reply": "好的，回到起点。", "actions": [{"type": "return_to_start", "duration_s": 4}]}
        elif any(k in ins for k in ("夹", "gripper", "张开", "open")):
            plan = {"reply": "张开夹爪。", "actions": [{"type": "gripper", "value": 40, "duration_s": 1.5}]}
        elif any(k in ins for k in ("抬", "raise", "lift")):
            plan = {"reply": "夹爪向上抬 4 厘米。", "actions": [
                {"type": "move_ee", "direction": "up", "distance_cm": 4, "duration_s": 3},
                {"type": "wait", "seconds": 1},
                {"type": "return_to_start", "duration_s": 3}]}
        elif any(k in ins for k in ("左", "右", "转", "pan")):
            plan = {"reply": "底座转 15 度。", "actions": [
                {"type": "move_relative", "joints": {"shoulder_pan": 15}, "duration_s": 3}]}
        else:
            plan = {"reply": "（mock）没听懂，不动。", "actions": []}
        return "```json\n" + json.dumps(plan, ensure_ascii=False) + "\n```"
