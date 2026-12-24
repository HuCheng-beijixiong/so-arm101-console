"""摄像头：枚举、设备解析、抓帧。

Linux 优先读 /sys/class/video4linux 和 /dev/v4l/by-id，并过滤 V4L2 metadata 节点；
没有 sysfs 时（Windows / macOS，或未挂载 sysfs）退回按索引探测，没有摄像头也不崩溃。

CAMERA_DEVICE 可以是数字索引（0 / "2"）、/dev/videoN，或 /dev/v4l/by-id/... 稳定路径。
Linux 默认 /dev/video0；Windows 默认索引 0。
"""
from __future__ import annotations

import base64
import os
import re
import sys
from pathlib import Path

from harness.paths import default_camera_device

DEFAULT_CAMERA_DEVICE = default_camera_device()

# V4L2 capability bits (linux/videodev2.h)
_V4L2_CAP_VIDEO_CAPTURE = 0x00000001
_V4L2_CAP_VIDEO_CAPTURE_MPLANE = 0x00001000
_V4L2_CAP_META_CAPTURE = 0x00800000
_V4L2_CAP_DEVICE_CAPS = 0x80000000
_VIDIOC_QUERYCAP = 0x80685600  # _IOR('V', 0, struct v4l2_capability) on Linux

_VIDEO_NAME_RE = re.compile(r"^video(\d+)$")
_DEV_VIDEO_RE = re.compile(r"^/dev/video(\d+)$")
_PROBE_MAX_INDEX = 10


class CameraError(Exception):
    pass


def camera_device():
    return os.environ.get("CAMERA_DEVICE") or default_camera_device()


def camera_enabled_from_env() -> bool:
    return os.environ.get("CAMERA_ENABLED", "0").strip().lower() in ("1", "true", "yes", "on")


def persist_camera_settings(*, device: str | None = None, enabled: bool | None = None) -> None:
    """把 CAMERA_DEVICE / CAMERA_ENABLED 写入现有 .env，并立刻让当前进程生效。"""
    from harness.api_settings import update_env_file

    updates: dict[str, str] = {}
    if device is not None:
        updates["CAMERA_DEVICE"] = str(device)
    if enabled is not None:
        updates["CAMERA_ENABLED"] = "1" if enabled else "0"
    if not updates:
        return
    update_env_file(updates)
    for k, v in updates.items():
        os.environ[k] = v


def _video_sort_key(name: str) -> tuple[int, str]:
    m = _VIDEO_NAME_RE.fullmatch(name)
    return (int(m.group(1)), name) if m else (10**9, name)


def _read_text(path: Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return None


def pretty_camera_name(raw: str | None) -> str:
    """把 sysfs 名字收成短标签：'2MP USB Camera: 2MP USB Camera' -> '2MP USB Camera'。"""
    s = (raw or "").strip()
    if not s:
        return "摄像头"
    if ":" in s:
        left = s.split(":", 1)[0].strip()
        if left:
            return left
    return s


def _by_id_map(by_id_dir: Path) -> dict[str, str]:
    """realpath(/dev/videoN) -> /dev/v4l/by-id/... 稳定路径。"""
    out: dict[str, str] = {}
    if not by_id_dir.is_dir():
        return out
    try:
        entries = list(by_id_dir.iterdir())
    except OSError:
        return out
    for p in entries:
        try:
            real = str(p.resolve())
        except OSError:
            continue
        # 同一节点可能有多个 by-id 名，优先 video-index0
        prev = out.get(real)
        if prev is None or ("video-index0" in p.name and "video-index0" not in Path(prev).name):
            out[real] = str(p)
    return out


def _query_v4l2_caps(dev_path: str) -> tuple[int, int] | None:
    """返回 (capabilities, device_caps)；打不开或非 Linux 时返回 None。"""
    if sys.platform != "linux":
        return None
    try:
        import fcntl
        import struct
    except ImportError:
        return None
    flags = os.O_RDONLY
    if hasattr(os, "O_NONBLOCK"):
        flags |= os.O_NONBLOCK
    try:
        fd = os.open(dev_path, flags)
    except OSError:
        return None
    try:
        buf = bytearray(104)
        fcntl.ioctl(fd, _VIDIOC_QUERYCAP, buf)
        caps, device_caps = struct.unpack_from("II", buf, 16 + 32 + 32 + 4)
        return int(caps), int(device_caps)
    except OSError:
        return None
    finally:
        try:
            os.close(fd)
        except OSError:
            pass


def _caps_are_capture(caps: int, device_caps: int) -> bool:
    effective = device_caps if (caps & _V4L2_CAP_DEVICE_CAPS and device_caps) else caps
    if effective & (_V4L2_CAP_VIDEO_CAPTURE | _V4L2_CAP_VIDEO_CAPTURE_MPLANE):
        return True
    return False


def _sysfs_index(node: Path) -> int | None:
    raw = _read_text(node / "index")
    if raw is None or not raw.isdigit():
        return None
    return int(raw)


def _is_capture_node(dev_path: str, sysfs_node: Path | None) -> bool:
    """True = 可采集画面。metadata-only 节点返回 False。查询失败时退回 sysfs index==0。"""
    queried = _query_v4l2_caps(dev_path)
    if queried is not None:
        return _caps_are_capture(*queried)
    if sysfs_node is not None:
        idx = _sysfs_index(sysfs_node)
        if idx is not None:
            return idx == 0
    return True


def _linux_sysfs_cameras(sysfs_root: Path, by_id_dir: Path, dev_root: Path) -> list[dict] | None:
    if not sysfs_root.is_dir():
        return None
    try:
        nodes = [p for p in sysfs_root.iterdir() if _VIDEO_NAME_RE.fullmatch(p.name)]
    except OSError:
        return None
    nodes.sort(key=lambda p: _video_sort_key(p.name))
    id_map = _by_id_map(by_id_dir)
    cameras: list[dict] = []
    for node in nodes:
        m = _VIDEO_NAME_RE.fullmatch(node.name)
        index = int(m.group(1))
        dev_path = str(dev_root / node.name)
        if not _is_capture_node(dev_path, node):
            continue
        raw_name = _read_text(node / "name") or node.name
        name = pretty_camera_name(raw_name)
        try:
            real = str(Path(dev_path).resolve()) if Path(dev_path).exists() else dev_path
        except OSError:
            real = dev_path
        by_id = id_map.get(real) or id_map.get(dev_path)
        cam_id = by_id or dev_path
        cameras.append({
            "id": cam_id,
            "path": dev_path,
            "index": index,
            "name": name,
            "raw_name": raw_name,
            "by_id": by_id,
            "label": f"{name} ({dev_path})",
        })
    return cameras


def _probe_index_cameras(max_index: int = _PROBE_MAX_INDEX) -> list[dict]:
    """没有 sysfs 时按索引探测。没有摄像头或没有 OpenCV 时返回空列表，不抛异常。"""
    cameras: list[dict] = []
    try:
        cv2, backend = _opencv_backend()
    except CameraError:
        # 没有 OpenCV：Linux 上至少列出存在的 /dev/videoN
        if sys.platform.startswith("linux"):
            for i in range(max_index):
                path = f"/dev/video{i}"
                if os.path.exists(path) and _is_capture_node(path, None):
                    cameras.append({
                        "id": path, "path": path, "index": i,
                        "name": f"摄像头 {i}", "raw_name": f"摄像头 {i}",
                        "by_id": None, "label": f"摄像头 {i} ({path})",
                    })
        return cameras
    for i in range(max_index):
        cap = None
        try:
            cap = cv2.VideoCapture(i, backend)
            opened = bool(cap is not None and cap.isOpened())
            if not opened:
                if cap is not None:
                    cap.release()
                cap = cv2.VideoCapture(i)
                opened = bool(cap is not None and cap.isOpened())
            if opened:
                cameras.append({
                    "id": str(i), "path": str(i), "index": i,
                    "name": f"摄像头 {i}", "raw_name": f"摄像头 {i}",
                    "by_id": None, "label": f"摄像头 {i}",
                })
        except Exception:  # noqa: BLE001
            continue
        finally:
            if cap is not None:
                try:
                    cap.release()
                except Exception:  # noqa: BLE001
                    pass
    return cameras


def list_cameras(*, sysfs_root: str | Path | None = None,
                 by_id_dir: str | Path | None = None,
                 dev_root: str | Path | None = None) -> list[dict]:
    """列出可用的视频采集摄像头。失败时返回空列表，不抛异常。"""
    try:
        sysfs = Path(sysfs_root) if sysfs_root is not None else Path("/sys/class/video4linux")
        by_id = Path(by_id_dir) if by_id_dir is not None else Path("/dev/v4l/by-id")
        devices = Path(dev_root) if dev_root is not None else Path("/dev")
        linux_list = _linux_sysfs_cameras(sysfs, by_id, devices)
        if linux_list is not None:
            return linux_list
        return _probe_index_cameras()
    except Exception:  # noqa: BLE001
        return []


def resolve_device_path(device) -> str | None:
    """把设备标识解析成真实路径（若存在）。数字索引在 Linux 上变成 /dev/videoN。"""
    if device is None:
        return None
    if isinstance(device, int):
        if sys.platform.startswith("linux"):
            return f"/dev/video{device}"
        return str(device)
    s = str(device).strip()
    if not s:
        return None
    if s.isdigit():
        if sys.platform.startswith("linux"):
            return f"/dev/video{int(s)}"
        return s
    path = Path(s)
    if path.exists() or s.startswith("/dev/"):
        try:
            if path.exists():
                return str(path.resolve())
        except OSError:
            pass
        return s
    return s


def devices_match(a, b) -> bool:
    """判断两个 CAMERA_DEVICE 写法是否指向同一摄像头。"""
    if a is None or b is None:
        return False
    sa, sb = str(a).strip(), str(b).strip()
    if sa == sb:
        return True
    ia, ib = _index_or_none(sa), _index_or_none(sb)
    if ia is not None and ib is not None and ia == ib:
        return True
    pa, pb = resolve_device_path(sa), resolve_device_path(sb)
    if pa and pb and pa == pb:
        return True
    if ia is not None and pb == f"/dev/video{ia}":
        return True
    if ib is not None and pa == f"/dev/video{ib}":
        return True
    return False


def match_listed_camera(device, cameras: list[dict] | None = None) -> dict | None:
    cameras = list_cameras() if cameras is None else cameras
    for cam in cameras:
        if devices_match(device, cam.get("id")) or devices_match(device, cam.get("path")):
            return cam
        if cam.get("by_id") and devices_match(device, cam["by_id"]):
            return cam
        if cam.get("index") is not None and devices_match(device, cam["index"]):
            return cam
    return None


def cameras_payload() -> dict:
    cameras = list_cameras()
    selected = camera_device()
    matched = match_listed_camera(selected, cameras)
    return {
        "cameras": cameras,
        "selected": matched["id"] if matched else str(selected),
        "device": str(selected),
        "enabled": camera_enabled_from_env(),
    }


def _index_or_none(device) -> int | None:
    if isinstance(device, int):
        return device
    s = str(device).strip()
    if s.isdigit():
        return int(s)
    m = _DEV_VIDEO_RE.fullmatch(s)
    if m:
        return int(m.group(1))
    path = Path(s)
    try:
        if path.exists():
            real = path.resolve()
            m = _DEV_VIDEO_RE.fullmatch(str(real))
            if m:
                return int(m.group(1))
            m = _VIDEO_NAME_RE.fullmatch(real.name)
            if m:
                return int(m.group(1))
    except OSError:
        pass
    return None


def _to_index(device) -> int:
    idx = _index_or_none(device)
    if idx is not None:
        return idx
    raise CameraError(f"无法识别的摄像头设备: {device}（应为 /dev/videoN、/dev/v4l/by-id/... 或数字索引）")


def opencv_source(device):
    """OpenCV VideoCapture 的打开参数：能解析成索引就用索引，否则把路径原样交给 OpenCV。"""
    idx = _index_or_none(device)
    if idx is not None:
        return idx
    s = str(device).strip()
    if s:
        return s
    raise CameraError(f"无法识别的摄像头设备: {device}（应为 /dev/videoN、/dev/v4l/by-id/... 或数字索引）")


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


def open_capture(device=None):
    """打开摄像头，返回 (cv2, VideoCapture)。调用方负责 release。"""
    cv2, backend = _opencv_backend()
    device = camera_device() if device is None else device
    source = opencv_source(device)
    cap = cv2.VideoCapture(source, backend)
    if not cap.isOpened() and not isinstance(source, int):
        cap.release()
        idx = _index_or_none(device)
        if idx is not None:
            cap = cv2.VideoCapture(idx, backend)
            source = idx
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(source)
    return cv2, cap


def open_error_text(device) -> str:
    """打不开摄像头时给用户看的提示：区分“设备不存在”和“被占用/无权限”。"""
    dev = str(device)
    check = resolve_device_path(dev) or dev
    if str(check).startswith("/dev/") and not os.path.exists(check):
        return f"没找到摄像头 {dev}（没插上，或设备号不对；可在界面里重新选择摄像头）"
    return f"打不开摄像头 {dev}（是否被其它程序占用，或没有权限？）"


def capture_frame_b64(device=None, width: int = 640, height: int = 480, quality: int = 80,
                      warmup: int = 10) -> str:
    """抓一帧，返回 JPEG 的 base64 字符串（不含 data: 前缀）。"""
    device = camera_device() if device is None else device
    cv2, cap = open_capture(device)
    try:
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
