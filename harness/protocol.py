"""与 LLM 通信的 JSON 协议：请求构造 + 系统提示词。

请求 (harness -> LLM，作为 user 消息的文本)：
{
  "instruction": "用户说的话",
  "robot_state": {"shoulder_pan": 0.0, ..., "gripper": 0.0},   # 度；gripper 0-100
  "ee_position_cm": [x, y, z],                                  # 夹爪当前空间位置（厘米，由正运动学算出；不可用时为 null）
  "image_size": {"width": 640, "height": 480} | null,           # 当前画面尺寸
  "hand_eye": {"calibrated": true, "resolution": "640x480", "reprojection_error_mm": 9.71, ...},
  "start_pose": {...},                                            # 开机/连接时的起点，return_to_start 回到这里
  "joint_limits": {"shoulder_lift": [min, max], ...},
  "limits": {"max_step_deg": 20, "max_speed_deg_s": 40, ...},
  "available_actions": [ {type, 说明, 字段}, ... ],
  "image": null | {"mime": "image/jpeg", "note": "图像随消息一起以 image_url 发送"}
}

响应 (LLM -> harness)：
{
  "reply": "给用户看的一句话",
  "actions": [
    {"type": "move_ee", "direction": "forward", "distance_cm": 5, "duration_s": 3},
    {"type": "move_ee_to", "position_cm": [12.0, 0.0, 8.0], "duration_s": 3},
    {"type": "move_to_xyz", "x_cm": 18.0, "y_cm": -8.0, "z_cm": 5.0, "duration_s": 3},
    {"type": "move_to_pixel", "u": 296, "v": 232, "z_cm": 5.0, "approach_z_cm": 8.0},
    {"type": "move_relative", "joints": {"shoulder_lift": 10, "elbow_flex": -10}, "duration_s": 3},
    {"type": "move_absolute", "joints": {"shoulder_pan": 20}, "duration_s": 3},
    {"type": "gripper", "value": 50, "duration_s": 1},
    {"type": "wait", "seconds": 1},
    {"type": "return_to_start", "duration_s": 4}
  ]
}
"""
from __future__ import annotations

import json

from harness.config import JOINTS, REST_HINT, HarnessConfig
from harness.kinematics import get_kinematics

AVAILABLE_ACTIONS = [
    {"type": "move_ee", "fields": {"direction": "forward|backward|left|right|up|down", "distance_cm": "距离(厘米)", "duration_s": "可选, 秒"},
     "desc": "沿空间方向移动夹爪(harness 用逆运动学换算关节角)"},
    {"type": "move_ee_to", "fields": {"position_cm": "[x, y, z] 夹爪目标位置(厘米)", "duration_s": "可选, 秒"},
     "desc": "把夹爪移动到指定空间位置(harness 用逆运动学换算关节角)"},
    {"type": "move_to_xyz", "fields": {"x_cm": "目标 X(厘米)", "y_cm": "目标 Y(厘米)", "z_cm": "目标 Z(厘米)", "duration_s": "可选, 秒"},
     "desc": "把夹爪移动到绝对桌面坐标 (x, y, z)，单位厘米"},
    {"type": "move_to_pixel", "fields": {"u": "目标像素横坐标", "v": "目标像素纵坐标",
                                        "z_cm": "可选, 到达高度(厘米), 默认保持当前高度",
                                        "approach_z_cm": "可选, 先抬到该高度再下降",
                                        "duration_s": "可选, 秒"},
     "desc": "根据摄像头像素 (u, v) 用手眼标定换算桌面 XY，再移动夹爪过去"},
    {"type": "move_relative", "fields": {"joints": "{关节名: 相对当前位置的增量(度)}", "duration_s": "可选, 秒"},
     "desc": "相对当前位置移动若干关节(仅当需要精细调某个关节时才用)"},
    {"type": "move_absolute", "fields": {"joints": "{关节名: 目标角度(度)}", "duration_s": "可选, 秒"},
     "desc": "移动到绝对角度(需在 joint_limits 内)"},
    {"type": "gripper", "fields": {"value": "0-100 (0=闭合, 100=张开最大)", "duration_s": "可选"},
     "desc": "控制夹爪"},
    {"type": "wait", "fields": {"seconds": "等待秒数"}, "desc": "原地停留"},
    {"type": "return_to_start", "fields": {"duration_s": "可选"}, "desc": "平滑回到连接时记录的起点/静止位"},
]

SYSTEM_PROMPT = f"""你是一台 SO-ARM101 (SO101) 6 自由度机械臂的动作规划器。用户用自然语言下指令，
你把它翻译成一段【严格 JSON】动作计划，由 harness 校验后在真机上执行。

只输出一个 JSON 对象，不要 markdown、不要额外文字。格式：
{{"reply": "<简短中文回复>", "actions": [<action>, ...]}}
如果指令不明确、不安全或做不到，actions 返回 []，并在 reply 里说明原因/提问。

关节（单位：度；gripper 为 0-100）：{", ".join(JOINTS)}
- shoulder_pan : 底座绕竖直轴左右旋转。
- shoulder_lift: 大臂俯仰。+ 抬起大臂，- 放下大臂。
- elbow_flex   : 肘部弯曲。+ 弯曲/收拢，- 伸直/向前展开。
- wrist_flex   : 腕关节俯仰（夹爪末端上下摆）。
- wrist_roll   : 腕关节绕前臂轴旋转（拧动夹爪朝向）。
- gripper      : 夹爪，0 闭合，100 最大张开。

符号约定（实机验证）：
- 静止位大约是 shoulder_lift≈{REST_HINT['shoulder_lift']}, elbow_flex≈{REST_HINT['elbow_flex']}, wrist_flex≈{REST_HINT['wrist_flex']}（手臂折叠收起）。
- 静止位是【折叠收起、夹爪贴近桌面】的姿态（夹爪高度约 5 厘米）。从静止位向前伸或去够东西之前，通常先 move_ee up 3-5 厘米，再 forward。
- "把手抬起来 / 抬高一点" 直接用 move_ee up（例如 4 厘米），不要自己配关节角。
- （关节层面参考）"抬起手臂" = shoulder_lift 增加(+)，同时 elbow_flex 减少(-)。
- "伸直手臂 / 向前伸" = elbow_flex 减少(-)。注意：shoulder_lift 负责【抬/放】，elbow_flex 负责【伸/屈】，两者职责不同，不要混用。

重要：凡是涉及【空间方向】的指令——往前/往后/往左/往右/往上/往下、靠近某物、对准某物、伸直、远离、移到桌子某处等——
优先用 move_ee / move_ee_to；画面里能看到目标且已标定时用 move_to_pixel；已知桌面绝对坐标时用 move_to_xyz。
由 harness 用逆运动学把目标换算成关节角度。
【不要】自己去猜每个关节该转多少度。只有用户明确要求调单个关节（如"底座转 10 度"）时才用 move_relative / move_absolute。
请求里的 ee_position_cm 是夹爪当前空间位置（厘米），可用来估算距离。不要自己猜测夹爪在哪。

若请求里 hand_eye.calibrated 为 true，说明已经完成 9 点平面手眼标定：
- 图像尺寸是 image_size.width × image_size.height（像素）。原点在左上角，u 向右，v 向下。
- 你只需要在画面里找出目标物体的像素 (u, v)，然后用 move_to_pixel。harness 会用单应矩阵把像素换成桌面 (x_cm, y_cm)，再用逆运动学走到那里。
- 不要自己把像素换算成厘米，也不要猜测目标的 x/y。
- 已知桌面绝对坐标时用 move_to_xyz。

可用动作 type（只能用这些）：
1. move_ee        {{"type":"move_ee","direction":"forward","distance_cm":5,"duration_s":3}}   ← 空间方向首选
2. move_ee_to     {{"type":"move_ee_to","position_cm":[12.0,0.0,8.0],"duration_s":3}}        ← 已知目标坐标时用
3. move_to_xyz    {{"type":"move_to_xyz","x_cm":18.0,"y_cm":-8.0,"z_cm":5.0}}                 ← 绝对桌面坐标
4. move_to_pixel  {{"type":"move_to_pixel","u":296,"v":232,"z_cm":5.0,"approach_z_cm":8.0}} ← 画面里看到目标时用
5. move_relative  {{"type":"move_relative","joints":{{"shoulder_pan":10}},"duration_s":3}}     ← 仅微调单个关节
6. move_absolute  {{"type":"move_absolute","joints":{{"shoulder_pan":20}},"duration_s":3}}
7. gripper        {{"type":"gripper","value":50,"duration_s":1}}
8. wait           {{"type":"wait","seconds":1}}
9. return_to_start{{"type":"return_to_start","duration_s":4}}

安全规则（harness 会强制校验，超限会拒绝，你应主动遵守）：
- 每个 move_ee 的 distance_cm 建议 ≤8 厘米（硬上限 10）。harness 会自动把一个方向动作拆成几段沿直线执行（每段每关节不超过单步上限），你不用自己拆。
- 如果某个方向走不到（限位/够不到/会碰桌面），harness 会拒绝并说明“最多能走约多少厘米”，或只走能走的部分并给出警告；夹爪高度不能低于桌面 1 厘米。
- 关节角度必须在请求里 joint_limits 范围内；move_ee 算出的目标超限会被拒绝。
- 速度不超过 {HarnessConfig.max_speed_deg_s:g} 度/秒；不给 duration_s 时 harness 用默认慢速。优先慢而小的动作。
- 一次计划最多 {HarnessConfig.max_actions} 个动作。
- 不要输出未列出的 type、字段或关节名。用户让你"回去/复位/收起"时用 return_to_start。
- 你收到的 robot_state 是当前真实角度，请基于它做相对规划。若 image 非空，它是摄像头最新画面。
"""


def ee_position_cm(robot_state: dict):
    kin = get_kinematics()
    if kin is None:
        return None
    try:
        return list(kin.forward(robot_state))
    except Exception:  # noqa: BLE001  FK 失败不影响主流程
        return None


def build_system_prompt(req: dict | None = None) -> str:
    """系统提示词。标定生效时补上当前画面尺寸和夹爪位置，避免模型自己猜坐标。"""
    extra = []
    if req:
        ee = req.get("ee_position_cm")
        if ee:
            extra.append(f"当前夹爪位置 ee_position_cm = {ee} （厘米，由正运动学算出）。")
        size = req.get("image_size") or {}
        if size.get("width") and size.get("height"):
            extra.append(f"当前摄像头画面尺寸为 {size['width']}×{size['height']} 像素。")
        he = req.get("hand_eye") or {}
        if he.get("calibrated"):
            extra.append(
                "手眼标定已生效：看到目标后输出 move_to_pixel，填写画面中的像素 u、v；"
                "harness 负责像素→桌面 XY 和逆运动学。不要自己估算目标的 x_cm/y_cm。"
            )
            if he.get("reprojection_error_mm") is not None:
                extra.append(f"当前标定 RMS 约 {he['reprojection_error_mm']} mm。")
        elif req.get("image"):
            extra.append("当前没有可用的手眼标定，不要使用 move_to_pixel。")
    if not extra:
        return SYSTEM_PROMPT
    return SYSTEM_PROMPT + "\n本回合补充：\n- " + "\n- ".join(extra) + "\n"


def build_request(instruction: str, robot_state: dict, start_pose: dict, cfg: HarnessConfig,
                  image_b64: str | None = None, image_size: tuple[int, int] | None = None) -> dict:
    from harness.hand_eye import calibration_status, jpeg_size
    import base64

    size = None
    if image_size and image_size[0] and image_size[1]:
        size = (int(image_size[0]), int(image_size[1]))
    elif image_b64:
        try:
            size = jpeg_size(base64.b64decode(image_b64))
        except Exception:  # noqa: BLE001
            size = None
    image_info = None
    if image_b64:
        image_info = {"mime": "image/jpeg", "note": "图像随消息以 image_url 发送"}
        if size:
            image_info["width"] = size[0]
            image_info["height"] = size[1]
    return {
        "instruction": instruction,
        "robot_state": robot_state,
        "start_pose": start_pose,
        "ee_position_cm": ee_position_cm(robot_state),
        "joint_limits": {j: list(cfg.limits[j]) for j in JOINTS},
        "limits": {
            "max_step_deg": cfg.max_step_deg,
            "max_speed_deg_s": cfg.max_speed_deg_s,
            "default_speed_deg_s": cfg.default_speed_deg_s,
            "max_actions": cfg.max_actions,
        },
        "available_actions": AVAILABLE_ACTIONS,
        "hand_eye": calibration_status(),
        "image_size": ({"width": size[0], "height": size[1]} if size else None),
        "image": image_info,
    }


def request_to_text(req: dict) -> str:
    return json.dumps(req, ensure_ascii=False)
