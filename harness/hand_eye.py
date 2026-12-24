"""9 点平面手眼标定：像素 (u, v) → 桌面坐标 (x, y)。

摄像头固定在桌面上方（eye-to-hand）。calibrate_tool 给出 3×3 单应矩阵 H，
把图像齐次坐标 (u, v, 1) 映到平台齐次坐标 (x, y, w)，再除以 w 得到毫米。
harness 运动学使用厘米，因此对外输出时再除以 10。

加载顺序：
1. 用户配置目录里的 hand_eye.json（界面粘贴/导入后写入）
2. 随包装发的 hand_eye_default.json（当前这台机器的 9 点标定）
"""
from __future__ import annotations

import json
import math
import re
import threading
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from harness.paths import config_dir, resource_dir

DEFAULT_CALIBRATION_NAME = "hand_eye_default.json"
USER_CALIBRATION_NAME = "hand_eye.json"
MM_PER_CM = 10.0

_NUM = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"
_HOMOGRAPHY_KEYS = (
    "homography",
    "image_to_platform",
    "H",
    "h",
    "matrix",
)


class HandEyeError(Exception):
    """标定缺失、格式不对、或像素无法映射。"""


@dataclass
class HandEyeCalibration:
    homography: np.ndarray
    frame_width: int
    frame_height: int
    unit: str = "mm"
    reprojection_error_mm: float | None = None
    mapping: str = "image_to_platform"
    source: str = "calibrate_tool"
    image_points: list = field(default_factory=list)
    platform_points: list = field(default_factory=list)
    path: str | None = None
    undistorted: bool = False

    def to_dict(self) -> dict:
        d = {
            "mapping": self.mapping,
            "unit": self.unit,
            "undistorted": bool(self.undistorted),
            "image_size": [int(self.frame_width), int(self.frame_height)],
            "frame_width": int(self.frame_width),
            "frame_height": int(self.frame_height),
            "homography": [[float(v) for v in row] for row in self.homography.tolist()],
            "source": self.source,
        }
        if self.reprojection_error_mm is not None:
            d["reprojection_error"] = float(self.reprojection_error_mm)
            d["reprojection_error_mm"] = float(self.reprojection_error_mm)
        if self.image_points:
            d["image_points"] = self.image_points
        if self.platform_points:
            d["platform_points"] = self.platform_points
        return d

    def scale_pixel(self, u: float, v: float, frame_size: tuple[int, int] | None) -> tuple[float, float]:
        """若实时画面分辨率与标定分辨率不同，先把 (u, v) 缩放到标定分辨率。"""
        if not frame_size:
            return float(u), float(v)
        w, h = int(frame_size[0]), int(frame_size[1])
        if w <= 0 or h <= 0:
            raise HandEyeError(f"画面尺寸无效：{frame_size}")
        if w == self.frame_width and h == self.frame_height:
            return float(u), float(v)
        return float(u) * self.frame_width / w, float(v) * self.frame_height / h

    def pixel_to_platform(self, u: float, v: float,
                          frame_size: tuple[int, int] | None = None) -> tuple[float, float]:
        """像素 → 平台坐标，单位与标定一致（默认毫米）。"""
        u_c, v_c = self.scale_pixel(u, v, frame_size)
        vec = self.homography @ np.array([u_c, v_c, 1.0], dtype=float)
        w = float(vec[2])
        if abs(w) < 1e-12:
            raise HandEyeError(f"像素 ({u:g}, {v:g}) 映射后齐次分量接近 0，无法换算")
        x = float(vec[0] / w)
        y = float(vec[1] / w)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise HandEyeError(f"像素 ({u:g}, {v:g}) 映射结果不是有限数")
        return x, y

    def pixel_to_xy_cm(self, u: float, v: float,
                       frame_size: tuple[int, int] | None = None) -> tuple[float, float]:
        """像素 → 桌面 (x_cm, y_cm)。标定单位是 mm 时除以 10。"""
        x, y = self.pixel_to_platform(u, v, frame_size)
        unit = (self.unit or "mm").strip().lower()
        if unit in ("mm", "millimeter", "millimetre", "毫米"):
            return x / MM_PER_CM, y / MM_PER_CM
        if unit in ("cm", "centimeter", "centimetre", "厘米"):
            return x, y
        if unit in ("m", "meter", "metre", "米"):
            return x * 100.0, y * 100.0
        raise HandEyeError(f"不支持的标定单位 {self.unit!r}（应为 mm / cm / m）")

    def rms_mm(self) -> float | None:
        """用标定点重算 RMS（毫米）。没有点对时退回文件里记录的误差。"""
        if self.image_points and self.platform_points and len(self.image_points) == len(self.platform_points):
            errs = []
            for img, plat in zip(self.image_points, self.platform_points):
                pred = self.pixel_to_platform(float(img[0]), float(img[1]))
                dx = pred[0] - float(plat[0])
                dy = pred[1] - float(plat[1])
                errs.append(dx * dx + dy * dy)
            if errs:
                rms = math.sqrt(sum(errs) / len(errs))
                unit = (self.unit or "mm").strip().lower()
                if unit in ("cm", "centimeter", "centimetre", "厘米"):
                    rms *= 10.0
                elif unit in ("m", "meter", "metre", "米"):
                    rms *= 1000.0
                return rms
        return self.reprojection_error_mm

    def public_status(self) -> dict:
        rms = self.rms_mm()
        if rms is None:
            rms = self.reprojection_error_mm
        return {
            "calibrated": True,
            "frame_width": int(self.frame_width),
            "frame_height": int(self.frame_height),
            "resolution": f"{int(self.frame_width)}x{int(self.frame_height)}",
            "unit": self.unit,
            "mapping": self.mapping,
            "reprojection_error_mm": None if rms is None else round(float(rms), 2),
            "source": self.source,
            "path": self.path,
            "n_points": min(len(self.image_points), len(self.platform_points)),
            "undistorted": bool(self.undistorted),
            "has_user_override": user_calibration_path().is_file(),
        }


def bundled_calibration_path() -> Path:
    return resource_dir() / DEFAULT_CALIBRATION_NAME


def user_calibration_path() -> Path:
    return config_dir() / USER_CALIBRATION_NAME


def _as_matrix(raw) -> np.ndarray:
    if isinstance(raw, str):
        raw = _parse_matrix_text(raw)
    try:
        H = np.array(raw, dtype=float)
    except (TypeError, ValueError) as e:
        raise HandEyeError(f"homography 不是数字矩阵：{e}") from e
    if H.shape == (9,):
        H = H.reshape(3, 3)
    if H.shape != (3, 3):
        raise HandEyeError(f"homography 必须是 3×3，收到形状 {H.shape}")
    if not np.isfinite(H).all():
        raise HandEyeError("homography 含有非有限数字")
    if abs(float(np.linalg.det(H))) < 1e-12:
        raise HandEyeError("homography 不可逆（行列式接近 0）")
    return H


def _parse_matrix_text(text: str):
    nums = [float(x) for x in re.findall(_NUM, text)]
    if len(nums) < 9:
        raise HandEyeError("找不到完整的 3×3 homography 矩阵")
    return [nums[0:3], nums[3:6], nums[6:9]]


def _pick(d: dict, *keys, default=None):
    for k in keys:
        if k in d and d[k] is not None:
            return d[k]
    return default


def _unwrap_payload(obj):
    if not isinstance(obj, dict):
        return obj
    for key in ("calibration", "hand_eye", "result", "data", "image_to_platform"):
        inner = obj.get(key)
        if isinstance(inner, dict) and any(k in inner for k in ("homography", "H", "matrix", "frame_width")):
            merged = dict(obj)
            merged.update(inner)
            return merged
        if key == "image_to_platform" and isinstance(inner, (list, tuple)):
            merged = dict(obj)
            merged.setdefault("homography", inner)
            return merged
    return obj


def calibration_from_mapping(obj: dict, *, path: str | None = None) -> HandEyeCalibration:
    obj = _unwrap_payload(obj)
    if not isinstance(obj, dict):
        raise HandEyeError("标定内容必须是 JSON 对象")
    H_raw = None
    for k in _HOMOGRAPHY_KEYS:
        if k in obj and obj[k] is not None and not isinstance(obj[k], dict):
            H_raw = obj[k]
            break
    if H_raw is None:
        raise HandEyeError("标定里缺少 homography / image_to_platform 矩阵")
    width = _pick(obj, "frame_width", "width", "image_width", "calib_width")
    height = _pick(obj, "frame_height", "height", "image_height", "calib_height")
    size = _pick(obj, "frame_size", "image_size", "resolution")
    if (width is None or height is None) and isinstance(size, (list, tuple)) and len(size) == 2:
        width, height = size
    if (width is None or height is None) and isinstance(size, str) and "x" in size.lower():
        a, b = re.split(r"[x×]", size.lower(), maxsplit=1)
        width, height = a.strip(), b.strip()
    if width is None or height is None:
        raise HandEyeError("标定里缺少 frame_width / frame_height")
    try:
        fw, fh = int(float(width)), int(float(height))
    except (TypeError, ValueError) as e:
        raise HandEyeError(f"画面尺寸无效：{width}×{height}") from e
    if fw <= 0 or fh <= 0:
        raise HandEyeError(f"画面尺寸无效：{fw}×{fh}")
    err = _pick(obj, "reprojection_error_mm", "rms_mm", "rms", "reprojection_error", "RMS")
    err_f = None
    if err is not None:
        try:
            err_f = float(err)
        except (TypeError, ValueError) as e:
            raise HandEyeError(f"reprojection_error_mm 无效：{err!r}") from e
    unit = str(_pick(obj, "unit", "units", default="mm"))
    image_points = _pick(obj, "image_points", "pixels", default=[]) or []
    platform_points = _pick(obj, "platform_points", "robot_points", "world_points", default=[]) or []
    return HandEyeCalibration(
        homography=_as_matrix(H_raw),
        frame_width=fw,
        frame_height=fh,
        unit=unit,
        reprojection_error_mm=err_f,
        mapping=str(_pick(obj, "mapping", default="image_to_platform")),
        source=str(_pick(obj, "source", default="calibrate_tool")),
        image_points=list(image_points),
        platform_points=list(platform_points),
        path=path,
        undistorted=bool(_pick(obj, "undistorted", default=False)),
    )


def _extract_json_object(text: str):
    s = text.strip()
    try:
        obj = json.loads(s)
        if isinstance(obj, dict):
            return obj
    except json.JSONDecodeError:
        pass
    start = s.find("{")
    while start != -1:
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
                        obj = None
                    if isinstance(obj, dict):
                        return obj
                    break
        start = s.find("{", start + 1)
    return None


def _kv_number(text: str, *keys) -> float | None:
    for key in keys:
        m = re.search(rf"(?:^|[\s,;]){re.escape(key)}\s*[:=]\s*({_NUM})", text, flags=re.I | re.M)
        if m:
            return float(m.group(1))
    return None


def _kv_text(text: str, *keys) -> str | None:
    for key in keys:
        m = re.search(rf"(?:^|[\s,;]){re.escape(key)}\s*[:=]\s*([^\s,;]+)", text, flags=re.I | re.M)
        if m:
            return m.group(1).strip().strip("\"'")
    return None


def _extract_homography_from_text(text: str):
    for key in _HOMOGRAPHY_KEYS:
        m = re.search(rf"{re.escape(key)}\s*[:=]?\s*(\[[\s\S]+?\])", text, flags=re.I)
        if m:
            blob = m.group(1)
            try:
                return json.loads(blob)
            except json.JSONDecodeError:
                try:
                    return _parse_matrix_text(blob)
                except HandEyeError:
                    pass
        m = re.search(
            rf"{re.escape(key)}\s*[:=]?\s*((?:{_NUM}[\s,]+{_NUM}[\s,]+{_NUM}\s*){{3}})",
            text,
            flags=re.I,
        )
        if m:
            return _parse_matrix_text(m.group(1))
    # 最后尝试：全文里连续 9 个数字且前面出现 matrix/homography 字样
    if re.search(r"homography|image_to_platform|\bH\b", text, flags=re.I):
        nums = [float(x) for x in re.findall(_NUM, text)]
        # 避免把 frame_width 等算进去：取最后 9 个更像矩阵的数，或正好 9 个
        if len(nums) >= 9:
            # 若文本里先出现 640/480，矩阵通常在后面
            return [nums[-9:-6], nums[-6:-3], nums[-3:]]
    return None


def parse_calibration_text(text: str) -> HandEyeCalibration:
    """解析 calibrate_tool 导出的 JSON，或粘贴的 key-value / 矩阵文本。"""
    if text is None or not str(text).strip():
        raise HandEyeError("标定内容为空")
    raw = str(text).strip()
    obj = _extract_json_object(raw)
    if obj is not None:
        try:
            return calibration_from_mapping(obj)
        except HandEyeError:
            # JSON 对象但不完整时，继续按文本补字段
            pass
    H = None
    if obj is not None:
        try:
            H = _unwrap_payload(obj)
            if isinstance(H, dict):
                for k in _HOMOGRAPHY_KEYS:
                    if k in H and H[k] is not None and not isinstance(H[k], dict):
                        H = H[k]
                        break
                else:
                    H = None
        except Exception:  # noqa: BLE001
            H = None
    if H is None:
        H = _extract_homography_from_text(raw)
    if H is None:
        raise HandEyeError("无法从粘贴内容里解析 homography 矩阵")
    width = _kv_number(raw, "frame_width", "image_width", "width")
    height = _kv_number(raw, "frame_height", "image_height", "height")
    if obj:
        width = width if width is not None else _pick(obj, "frame_width", "width")
        height = height if height is not None else _pick(obj, "frame_height", "height")
    if width is None or height is None:
        m = re.search(rf"({_NUM})\s*[x×]\s*({_NUM})", raw)
        if m:
            width, height = float(m.group(1)), float(m.group(2))
    if width is None or height is None:
        raise HandEyeError("无法从粘贴内容里解析 frame_width / frame_height")
    err = _kv_number(raw, "reprojection_error_mm", "rms_mm", "RMS", "rms")
    unit = _kv_text(raw, "unit", "units") or "mm"
    mapping = _kv_text(raw, "mapping") or "image_to_platform"
    payload = {
        "homography": H,
        "frame_width": width,
        "frame_height": height,
        "unit": unit,
        "mapping": mapping,
        "source": "calibrate_tool",
    }
    if err is not None:
        payload["reprojection_error_mm"] = err
    if obj:
        for k in ("image_points", "platform_points"):
            if k in obj:
                payload[k] = obj[k]
    return calibration_from_mapping(payload)


def parse_calibration(data) -> HandEyeCalibration:
    if isinstance(data, HandEyeCalibration):
        return data
    if isinstance(data, dict):
        if "text" in data and isinstance(data["text"], str) and "homography" not in data:
            return parse_calibration_text(data["text"])
        return calibration_from_mapping(data)
    if isinstance(data, (bytes, bytearray)):
        data = data.decode("utf-8")
    if isinstance(data, str):
        return parse_calibration_text(data)
    raise HandEyeError(f"无法解析的标定类型：{type(data).__name__}")


def load_calibration_file(path: Path) -> HandEyeCalibration:
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as e:
        raise HandEyeError(f"读不到标定文件 {path}：{e}") from e
    cal = parse_calibration_text(text)
    cal.path = str(path)
    if not cal.source or cal.source == "calibrate_tool":
        cal.source = path.name
    return cal


def save_calibration(cal: HandEyeCalibration, path: Path | None = None) -> Path:
    path = Path(path) if path is not None else user_calibration_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = cal.to_dict()
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    cal.path = str(path)
    return path


def load_active_calibration() -> HandEyeCalibration:
    user = user_calibration_path()
    if user.is_file():
        return load_calibration_file(user)
    bundled = bundled_calibration_path()
    if bundled.is_file():
        cal = load_calibration_file(bundled)
        cal.source = "default"
        return cal
    raise HandEyeError("没有可用的手眼标定文件")


_cache_lock = threading.Lock()
_cached: HandEyeCalibration | None = None
_cached_error: str | None = None
_cache_loaded = False


def reload_calibration() -> HandEyeCalibration | None:
    global _cached, _cached_error, _cache_loaded
    with _cache_lock:
        _cache_loaded = True
        try:
            _cached = load_active_calibration()
            _cached_error = None
        except HandEyeError as e:
            _cached = None
            _cached_error = str(e)
        except Exception as e:  # noqa: BLE001
            _cached = None
            _cached_error = f"加载手眼标定失败：{e}"
        return _cached


def get_calibration() -> HandEyeCalibration | None:
    if not _cache_loaded:
        reload_calibration()
    return _cached


def calibration_error() -> str | None:
    if not _cache_loaded:
        reload_calibration()
    return _cached_error


def calibration_status() -> dict:
    cal = get_calibration()
    if cal is None:
        return {
            "calibrated": False,
            "error": calibration_error() or "未标定",
            "frame_width": None,
            "frame_height": None,
            "resolution": None,
            "reprojection_error_mm": None,
            "has_user_override": user_calibration_path().is_file(),
        }
    st = cal.public_status()
    st["has_user_override"] = user_calibration_path().is_file()
    return st


def import_calibration(data) -> HandEyeCalibration:
    """解析并保存为用户标定，随后立即生效。"""
    cal = parse_calibration(data)
    save_calibration(cal)
    reload_calibration()
    loaded = get_calibration()
    if loaded is None:
        raise HandEyeError(calibration_error() or "保存后重新加载失败")
    return loaded


def reset_calibration() -> HandEyeCalibration:
    """删除用户 hand_eye.json，立即回到内置默认标定。"""
    user = user_calibration_path()
    if user.is_file():
        try:
            user.unlink()
        except OSError as e:
            raise HandEyeError(f"无法删除用户标定 {user}：{e}") from e
    reload_calibration()
    loaded = get_calibration()
    if loaded is None:
        raise HandEyeError(calibration_error() or "恢复默认标定失败")
    return loaded


def jpeg_size(jpeg: bytes) -> tuple[int, int] | None:
    """从 JPEG 字节里读宽高（不解码像素）。失败返回 None。"""
    if not jpeg or len(jpeg) < 4 or jpeg[0:2] != b"\xff\xd8":
        return None
    i = 2
    n = len(jpeg)
    while i + 9 < n:
        if jpeg[i] != 0xFF:
            i += 1
            continue
        marker = jpeg[i + 1]
        if marker in (0xD8, 0xD9) or marker == 0x01 or (0xD0 <= marker <= 0xD7):
            i += 2
            continue
        if i + 3 >= n:
            break
        seglen = int.from_bytes(jpeg[i + 2:i + 4], "big")
        if seglen < 2:
            break
        # SOF0..SOF3 / SOF5..SOF7 / SOF9..SOF11 / SOF13..SOF15
        if marker in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            if i + 8 < n:
                h = int.from_bytes(jpeg[i + 5:i + 7], "big")
                w = int.from_bytes(jpeg[i + 7:i + 9], "big")
                if w > 0 and h > 0:
                    return w, h
            return None
        i += 2 + seglen
    return None
