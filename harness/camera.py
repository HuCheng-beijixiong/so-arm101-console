"""摄像头：跨平台默认设备；OpenCV VideoCapture 使用整数索引。

Linux 默认 /dev/video0（可用 CAMERA_DEVICE 覆盖）；Windows 默认索引 0。
"""
from __future__ import annotations

import base64
import os
import re
import sys

from harness.paths import default_camera_device

DEFAULT_CAMERA_DEVICE = default_camera_device()


class CameraError(Exception):
    pass


def camera_device():
    return os.environ.get("CAMERA_DEVICE") or default_camera_device()


def _to_index(device) -> int:
    if isinstance(device, int):
        return device
    s = str(device).strip()
    if s.isdigit():
        return int(s)
    m = re.fullmatch(r"/dev/video(\d+)", s)
    if m:
        return int(m.group(1))
    # Windows-style COM-like names are not cameras; reject clearly
    raise CameraError(f"无法识别的摄像头设备: {device}（应为 /dev/videoN 或数字索引）")


def _opencv_backend():
    try:
        import cv2
    except ImportError as e:
        raise CameraError("未安装 opencv-python，无法使用摄像头") from e
    if sys.platform == "win32":
        return cv2, cv2.CAP_DSHOW
    if sys.platform == "darwin":
        return cv2, cv2.CAP_AVFOUNDATION
    return cv2, cv2.CAP_V4L2



def open_error_text(device) -> str:
    """打不开摄像头时给用户看的提示：区分“设备不存在”和“被占用/无权限”。"""
    import os
    dev = str(device)
    if dev.startswith("/dev/") and not os.path.exists(dev):
        return f"没找到摄像头 {dev}（没插上，或设备号不对；可在配置文件 .env 里改 CAMERA_DEVICE）"
    return f"打不开摄像头 {dev}（是否被其它程序占用，或没有权限？）"


def capture_frame_b64(device=None, width: int = 640, height: int = 480, quality: int = 80,
                      warmup: int = 10) -> str:
    """抓一帧，返回 JPEG 的 base64 字符串（不含 data: 前缀）。"""
    cv2, backend = _opencv_backend()
    device = camera_device() if device is None else device
    idx = _to_index(device)
    cap = cv2.VideoCapture(idx, backend)
    try:
        if not cap.isOpened():
            # Fallback: let OpenCV pick a default backend
            cap.release()
            cap = cv2.VideoCapture(idx)
        if not cap.isOpened():
            raise CameraError(open_error_text(device))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        for _ in range(warmup):
            cap.read()
        ok, frame = cap.read()
        if not ok:
            raise CameraError("读取摄像头画面失败")
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise CameraError("JPEG 编码失败")
        return base64.b64encode(buf.tobytes()).decode()
    finally:
        cap.release()
