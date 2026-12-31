"""常开的摄像头读取线程：预览和发给 LLM 的图像共用同一个设备句柄。

之前的 capture_frame_b64 每次调用都重新打开/关闭摄像头（还要丢 10 帧等曝光）。
前端要实时预览，所以这里只打开一次，后台线程持续读帧，保存最新一帧 JPEG。
预览（MJPEG）和发给 LLM 的图都从这一帧取，不会互相抢设备。
切换摄像头时先停掉旧句柄再打开新设备，避免两个采集端同时占用。
"""
from __future__ import annotations

import base64
import threading
import time

from harness.camera import CameraError, camera_device, open_capture, open_error_text


class CameraStream:
    def __init__(self, device: str | None = None, width: int = 640, height: int = 480, quality: int = 80):
        self.device = device or camera_device()
        self.width = width
        self.height = height
        self.quality = quality
        self._lock = threading.Lock()
        self._jpeg: bytes | None = None
        self._frame = None
        self._frame_size: tuple[int, int] | None = None
        self._seq = 0
        self._mean: float | None = None
        self._last_frame_t = 0.0
        self._error: str | None = None
        self._privacy: bool | None = None
        self._privacy_t = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._generation = 0

    # ---- 生命周期 ----
    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="camera-stream", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3)
            if not self._thread.is_alive():
                self._thread = None

    def switch_device(self, device: str):
        """关掉当前设备，改用新摄像头。若原先在采集，则立刻重新打开。"""
        was_running = bool(self._thread and self._thread.is_alive())
        self.stop()
        with self._lock:
            self.device = str(device)
            self._jpeg = None
            self._frame = None
            self._frame_size = None
            self._seq += 1
            self._mean = None
            self._last_frame_t = 0.0
            self._error = None
            self._privacy = None
            self._privacy_t = 0.0
            self._generation += 1
        if was_running:
            self.start()

    # ---- 后台线程 ----
    def _run(self):
        generation = self._generation
        try:
            from harness.camera import _opencv_backend
            _opencv_backend()
        except CameraError as e:
            with self._lock:
                if generation == self._generation:
                    self._error = str(e)
            return
        while not self._stop.is_set():
            if generation != self._generation:
                return
            device = self.device
            try:
                cv2, cap = open_capture(device)
            except CameraError as e:
                with self._lock:
                    if generation == self._generation:
                        self._error = str(e)
                        self._jpeg = None
                self._stop.wait(2.0)
                continue
            if not cap.isOpened():
                cap.release()
                with self._lock:
                    if generation == self._generation:
                        self._error = open_error_text(device)
                        self._jpeg = None
                self._stop.wait(2.0)
                continue
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            warmup = 10  # 丢掉前几帧，等自动曝光稳定
            fails = 0
            try:
                while not self._stop.is_set() and generation == self._generation:
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        fails += 1
                        if fails > 30:
                            with self._lock:
                                if generation == self._generation:
                                    self._error = "读取摄像头画面失败，正在重试"
                            break
                        time.sleep(0.05)
                        continue
                    fails = 0
                    if warmup > 0:
                        warmup -= 1
                        continue
                    mean = float(frame.mean())
                    fh, fw = int(frame.shape[0]), int(frame.shape[1])
                    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                    if not ok:
                        continue
                    with self._lock:
                        if generation != self._generation:
                            break
                        self._jpeg = buf.tobytes()
                        self._frame = frame.copy()
                        self._frame_size = (fw, fh)
                        self._seq += 1
                        self._mean = mean
                        self._last_frame_t = time.time()
                        self._error = None
            finally:
                cap.release()
            if not self._stop.is_set() and generation == self._generation:
                self._stop.wait(1.0)

    # ---- 隐私开关（UVC privacy 控制，只读）----
    def _read_privacy(self) -> bool | None:
        now = time.time()
        if now - self._privacy_t < 3.0:
            return self._privacy
        self._privacy_t = now
        import subprocess
        try:
            out = subprocess.run(["v4l2-ctl", "-d", str(self.device), "--get-ctrl", "privacy"],
                                 capture_output=True, text=True, timeout=2).stdout
            val = out.strip().split(":")[-1].strip()
            self._privacy = (val == "1") if val in ("0", "1") else None
        except Exception:  # noqa: BLE001
            self._privacy = None
        return self._privacy

    # ---- 对外 ----
    def latest_jpeg(self) -> tuple[bytes | None, int]:
        with self._lock:
            return self._jpeg, self._seq

    def latest_frame(self):
        """最新一帧 BGR 图像的副本。没有画面时返回 None。"""
        with self._lock:
            frame = None if self._frame is None else self._frame.copy()
            jpeg = self._jpeg
        if frame is not None:
            return frame
        if not jpeg:
            return None
        try:
            import cv2
            import numpy as np
            arr = np.frombuffer(jpeg, dtype=np.uint8)
            decoded = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            return decoded
        except Exception:  # noqa: BLE001
            return None

    def inject_frame(self, frame, quality: int | None = None):
        """测试/演示：直接写入一帧 BGR，不打开真实摄像头。"""
        import cv2
        img = frame
        fh, fw = int(img.shape[0]), int(img.shape[1])
        q = self.quality if quality is None else int(quality)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])
        if not ok:
            raise CameraError("无法编码测试画面")
        with self._lock:
            self._frame = img.copy()
            self._jpeg = buf.tobytes()
            self._frame_size = (fw, fh)
            self._seq += 1
            self._mean = float(img.mean())
            self._last_frame_t = time.time()
            self._error = None

    def latest_b64(self, max_age_s: float = 2.0) -> str:
        """给 LLM 用的最新一帧（base64 JPEG）。没有可用画面时抛 CameraError。"""
        with self._lock:
            jpeg, t, err = self._jpeg, self._last_frame_t, self._error
        if jpeg is None:
            raise CameraError(err or "摄像头还没有画面")
        if time.time() - t > max_age_s:
            raise CameraError("摄像头画面已停止更新")
        return base64.b64encode(jpeg).decode()

    def latest_size(self) -> tuple[int, int] | None:
        with self._lock:
            return self._frame_size

    def status(self) -> dict:
        with self._lock:
            has = self._jpeg is not None
            mean = self._mean
            err = self._error
            size = self._frame_size
            age = time.time() - self._last_frame_t if self._last_frame_t else None
        privacy = self._read_privacy()
        black = bool(has and mean is not None and mean < 3.0)
        hint = None
        if black and privacy:
            hint = "画面全黑：摄像头的隐私开关（电子挡板）是打开的，请按键盘上的摄像头开关或检查物理挡板"
        elif black:
            hint = "画面全黑：可能镜头被挡住，或环境太暗"
        return {
            "device": self.device,
            "ok": has and not err and (age is None or age < 3.0),
            "error": err,
            "width": None if not size else size[0],
            "height": None if not size else size[1],
            "brightness": None if mean is None else round(mean, 1),
            "black": black,
            "privacy": privacy,
            "hint": hint,
        }
