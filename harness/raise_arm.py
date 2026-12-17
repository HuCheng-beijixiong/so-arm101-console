#!/usr/bin/env python
"""SO-ARM101 从臂：小角度抬手测试（真机，会动！）。

方向（实机验证）：抬手 = shoulder_lift 增加(+)、elbow_flex 减少(-)。默认 --delta 就是抬起。
流程：连接 -> 读当前位置 -> 分步慢慢抬 delta 度 -> 保持 -> 原路回起点 -> 断开。
用法：
    python harness/raise_arm.py --port /dev/ttyACM0 --id my_follower --delta 10
负数 delta = 往反方向（会顶到机械限位，一般不要用）。
"""
import argparse
import time

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
MAX_DELTA = 20.0


def move_smoothly(robot, start, target, steps, dt):
    for i in range(1, steps + 1):
        a = i / steps
        a = a * a * (3 - 2 * a)  # smoothstep，起止更柔和
        robot.send_action({k: start[k] + (target[k] - start[k]) * a for k in start})
        time.sleep(dt)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--id", default="my_follower", help="校准时用的 robot id，必须一致")
    p.add_argument("--delta", type=float, default=10.0, help=f"抬手角度（度，正=抬起），上限 {MAX_DELTA:g}")
    p.add_argument("--hold", type=float, default=1.5, help="到位后保持秒数")
    p.add_argument("--steps", type=int, default=60)
    p.add_argument("--dt", type=float, default=0.03)
    args = p.parse_args()

    delta = max(-MAX_DELTA, min(MAX_DELTA, args.delta))  # 安全限幅
    # max_relative_target：每次指令单关节最多移动 5 度，双保险
    robot = SO101Follower(SO101FollowerConfig(port=args.port, id=args.id, max_relative_target=5.0))
    robot.connect()
    try:
        obs = robot.get_observation()
        start = {f"{j}.pos": float(obs[f"{j}.pos"]) for j in JOINTS}
        print("起始位置:", {k: round(v, 1) for k, v in start.items()})

        target = dict(start)
        target["shoulder_lift.pos"] += delta  # 抬手：肩 +
        target["elbow_flex.pos"] -= delta     # 抬手：肘 -

        print(f"抬手 {delta} 度 ...")
        move_smoothly(robot, start, target, args.steps, args.dt)
        time.sleep(args.hold)
        print("回到起始位置 ...")
        move_smoothly(robot, target, start, args.steps, args.dt)
        time.sleep(0.5)
        print("完成")
    finally:
        robot.disconnect()


if __name__ == "__main__":
    main()
