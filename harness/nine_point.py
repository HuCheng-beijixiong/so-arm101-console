"""内置九点手眼标定：圆点阵检测、选点、单应求解与误差。

用户把 5×7（或 7×5）对称圆点阵放在桌面上，固定摄像头拍一张图。
本模块用 OpenCV 找出圆心，再按阅读顺序取出分布均匀的 9 个点，
配合机械臂末端 FK 的平台坐标 (X_mm, Y_mm) 求出 image→platform 单应矩阵。
"""
from __future__ import annotations

import math
from typing import Iterable

import numpy as np

DEFAULT_COLS = 5
DEFAULT_ROWS = 7
NINE = 9
OUTLIER_MIN_MM = 8.0
OUTLIER_RMS_FACTOR = 2.0


class NinePointError(Exception):
    """检测失败、点数不够、或单应无法求解。"""


def _as_points(points, n: int | None = None, label: str = "点") -> np.ndarray:
    try:
        arr = np.asarray(points, dtype=float)
    except (TypeError, ValueError) as e:
        raise NinePointError(f"{label}不是有效数字") from e
    if arr.ndim != 2 or arr.shape[1] != 2:
        raise NinePointError(f"{label}必须是 [x, y] 列表")
    if n is not None and arr.shape[0] != n:
        raise NinePointError(f"需要 {n} 个{label}，收到 {arr.shape[0]} 个")
    if not np.isfinite(arr).all():
        raise NinePointError(f"{label}含有非有限数字")
    return arr


def _require_cv2():
    try:
        import cv2  # noqa: WPS433
    except Exception as e:  # noqa: BLE001
        raise NinePointError(f"OpenCV 不可用，无法检测圆点阵：{e}") from e
    return cv2


def _blob_detector(cv2, invert: bool = False):
    params = cv2.SimpleBlobDetector_Params()
    params.filterByArea = True
    params.minArea = 12
    params.maxArea = 80_000
    params.filterByCircularity = True
    params.minCircularity = 0.55
    params.filterByConvexity = False
    params.filterByInertia = False
    params.filterByColor = True
    params.blobColor = 255 if invert else 0
    return cv2.SimpleBlobDetector_create(params)


def _try_find_grid(cv2, gray: np.ndarray, cols: int, rows: int):
    flags = cv2.CALIB_CB_SYMMETRIC_GRID
    pattern = (int(cols), int(rows))
    found, centers = cv2.findCirclesGrid(gray, pattern, flags=flags)
    if found and centers is not None and len(centers) == cols * rows:
        return centers.reshape(-1, 2)
    found, centers = cv2.findCirclesGrid(
        gray, pattern, flags=flags, blobDetector=_blob_detector(cv2, invert=False),
    )
    if found and centers is not None and len(centers) == cols * rows:
        return centers.reshape(-1, 2)
    inv = cv2.bitwise_not(gray)
    found, centers = cv2.findCirclesGrid(
        inv, pattern, flags=flags, blobDetector=_blob_detector(cv2, invert=False),
    )
    if found and centers is not None and len(centers) == cols * rows:
        return centers.reshape(-1, 2)
    found, centers = cv2.findCirclesGrid(
        gray, pattern, flags=flags | cv2.CALIB_CB_CLUSTERING,
    )
    if found and centers is not None and len(centers) == cols * rows:
        return centers.reshape(-1, 2)
    return None


def _grid_axes(grid: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    row_dir = grid[0, -1] - grid[0, 0]
    col_dir = grid[-1, 0] - grid[0, 0]
    return row_dir, col_dir


def orient_grid_reading_order(centers: np.ndarray, cols: int, rows: int) -> tuple[np.ndarray, int, int]:
    """把圆心排成阅读顺序：先行后列，尽量左→右、上→下。必要时转置 5×7 / 7×5。"""
    pts = np.asarray(centers, dtype=float).reshape(-1, 2)
    if pts.shape[0] != cols * rows:
        raise NinePointError(f"圆心数量 {pts.shape[0]} 与 {cols}×{rows} 不符")
    grid = pts.reshape(rows, cols, 2)
    row_dir, col_dir = _grid_axes(grid)
    row_more_vertical = abs(float(row_dir[1])) > abs(float(row_dir[0])) + 1e-6
    col_more_horizontal = abs(float(col_dir[0])) > abs(float(col_dir[1])) + 1e-6
    if row_more_vertical and col_more_horizontal:
        grid = np.transpose(grid, (1, 0, 2))
        cols, rows = rows, cols
    if grid[0, 0, 0] > grid[0, -1, 0]:
        grid = grid[:, ::-1, :]
    if grid[0, 0, 1] > grid[-1, 0, 1]:
        grid = grid[::-1, :, :]
    # 若左右颠倒后上下又反了，再校正一次
    if grid[0, 0, 0] > grid[0, -1, 0]:
        grid = grid[:, ::-1, :]
    return grid.reshape(-1, 2), int(cols), int(rows)


def _sample_indices(n: int) -> list[int]:
    if n < 3:
        raise NinePointError(f"圆点阵至少需要 3 行/列才能取 3×3 九点，收到 {n}")
    return [0, n // 2, n - 1]


def select_nine_points(centers, cols: int, rows: int) -> list[list[float]]:
    """从完整圆点阵按阅读顺序取 3×3 共 9 个分布均匀的点，编号 1–9。"""
    cols, rows = int(cols), int(rows)
    pts = _as_points(centers, cols * rows, "圆心")
    ordered, cols, rows = orient_grid_reading_order(pts, cols, rows)
    grid = ordered.reshape(rows, cols, 2)
    rs = _sample_indices(rows)
    cs = _sample_indices(cols)
    nine = []
    for r in rs:
        for c in cs:
            u, v = grid[r, c]
            nine.append([float(u), float(v)])
    return nine


def detect_circle_grid(frame, cols: int = DEFAULT_COLS, rows: int = DEFAULT_ROWS,
                       try_swap: bool = True) -> dict:
    """在 BGR/灰度图上检测对称圆点阵，并返回全部圆心与 9 个标定点。"""
    cv2 = _require_cv2()
    if frame is None:
        raise NinePointError("没有标定图像")
    img = np.asarray(frame)
    if img.ndim == 3:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    elif img.ndim == 2:
        gray = img
    else:
        raise NinePointError("标定图像格式无效")
    try:
        cols_i, rows_i = int(cols), int(rows)
    except (TypeError, ValueError) as e:
        raise NinePointError("cols / rows 必须是整数") from e
    if cols_i < 3 or rows_i < 3:
        raise NinePointError("cols 和 rows 都必须 ≥ 3")
    if cols_i * rows_i > 200:
        raise NinePointError("圆点阵尺寸过大")

    candidates: list[tuple[int, int]] = [(cols_i, rows_i)]
    if try_swap and (rows_i, cols_i) != (cols_i, rows_i):
        candidates.append((rows_i, cols_i))

    last_error = f"没有检测到 {cols_i}×{rows_i} 对称圆点阵"
    for c, r in candidates:
        centers = _try_find_grid(cv2, gray, c, r)
        if centers is None:
            continue
        try:
            ordered, used_cols, used_rows = orient_grid_reading_order(centers, c, r)
            nine = select_nine_points(ordered, used_cols, used_rows)
        except NinePointError as e:
            last_error = str(e)
            continue
        return {
            "ok": True,
            "cols": used_cols,
            "rows": used_rows,
            "requested_cols": cols_i,
            "requested_rows": rows_i,
            "swapped": (used_cols, used_rows) != (cols_i, rows_i),
            "grid_points": [[float(u), float(v)] for u, v in ordered],
            "image_points": nine,
            "width": int(gray.shape[1]),
            "height": int(gray.shape[0]),
        }
    raise NinePointError(last_error + "。可改 cols/rows，或在图上手动点 9 个点。")


def draw_overlay(frame, image_points: Iterable | None = None,
                 grid_points: Iterable | None = None) -> np.ndarray:
    """在图上画出全部圆心和编号 1–9 的标定点。"""
    cv2 = _require_cv2()
    img = np.asarray(frame)
    if img.ndim == 2:
        canvas = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    else:
        canvas = img.copy()
    if grid_points:
        for u, v in grid_points:
            cv2.circle(canvas, (int(round(u)), int(round(v))), 4, (180, 180, 180), 1, cv2.LINE_AA)
    if image_points:
        colors = [
            (37, 99, 235), (14, 165, 233), (16, 185, 129),
            (245, 158, 11), (239, 68, 68), (168, 85, 247),
            (236, 72, 153), (20, 184, 166), (99, 102, 241),
        ]
        for i, pt in enumerate(image_points):
            if pt is None:
                continue
            u, v = float(pt[0]), float(pt[1])
            color = colors[i % len(colors)]
            center = (int(round(u)), int(round(v)))
            cv2.circle(canvas, center, 14, color, 2, cv2.LINE_AA)
            cv2.circle(canvas, center, 3, color, -1, cv2.LINE_AA)
            label = str(i + 1)
            cv2.putText(canvas, label, (center[0] + 12, center[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, label, (center[0] + 12, center[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)
    return canvas


def _homography_dlt(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    n = src.shape[0]
    A = []
    for i in range(n):
        u, v = src[i]
        x, y = dst[i]
        A.append([-u, -v, -1, 0, 0, 0, u * x, v * x, x])
        A.append([0, 0, 0, -u, -v, -1, u * y, v * y, y])
    _, _, vt = np.linalg.svd(np.asarray(A, dtype=float))
    H = vt[-1].reshape(3, 3)
    if abs(H[2, 2]) > 1e-12:
        H = H / H[2, 2]
    return H


def apply_homography(H: np.ndarray, u: float, v: float) -> tuple[float, float]:
    vec = np.asarray(H, dtype=float) @ np.array([float(u), float(v), 1.0])
    w = float(vec[2])
    if abs(w) < 1e-12:
        raise NinePointError(f"像素 ({u:g}, {v:g}) 映射后齐次分量接近 0")
    x, y = float(vec[0] / w), float(vec[1] / w)
    if not (math.isfinite(x) and math.isfinite(y)):
        raise NinePointError("单应映射结果不是有限数")
    return x, y


def solve_homography(image_points, platform_points) -> dict:
    """由 9 组 (u,v)→(X_mm,Y_mm) 求单应，并返回 RMS 与逐点误差。"""
    src = _as_points(image_points, NINE, "像素点")
    dst = _as_points(platform_points, NINE, "平台点")
    H = None
    try:
        cv2 = _require_cv2()
        H_cv, _ = cv2.findHomography(src, dst, method=0)
        if H_cv is not None:
            H = np.asarray(H_cv, dtype=float)
    except NinePointError:
        H = None
    except Exception:  # noqa: BLE001
        H = None
    if H is None or H.shape != (3, 3) or not np.isfinite(H).all():
        H = _homography_dlt(src, dst)
    if abs(float(np.linalg.det(H))) < 1e-12:
        raise NinePointError("单应矩阵不可逆，请检查 9 个点是否共线或坐标填错")

    per_point = []
    sq = []
    for i in range(NINE):
        pred_x, pred_y = apply_homography(H, float(src[i, 0]), float(src[i, 1]))
        dx = pred_x - float(dst[i, 0])
        dy = pred_y - float(dst[i, 1])
        err = math.sqrt(dx * dx + dy * dy)
        sq.append(err * err)
        per_point.append({
            "index": i + 1,
            "u": float(src[i, 0]),
            "v": float(src[i, 1]),
            "x_mm": float(dst[i, 0]),
            "y_mm": float(dst[i, 1]),
            "pred_x_mm": pred_x,
            "pred_y_mm": pred_y,
            "error_mm": err,
        })
    rms = math.sqrt(sum(sq) / NINE)
    thresh = max(OUTLIER_MIN_MM, OUTLIER_RMS_FACTOR * rms)
    outliers = []
    for item in per_point:
        item["outlier"] = bool(item["error_mm"] > thresh and item["error_mm"] > rms + 1e-6)
        item["error_mm"] = round(float(item["error_mm"]), 3)
        item["pred_x_mm"] = round(float(item["pred_x_mm"]), 3)
        item["pred_y_mm"] = round(float(item["pred_y_mm"]), 3)
        if item["outlier"]:
            outliers.append(item["index"])
    return {
        "homography": [[float(v) for v in row] for row in H.tolist()],
        "rms_mm": float(rms),
        "reprojection_error_mm": float(rms),
        "per_point": per_point,
        "outliers": outliers,
        "outlier_threshold_mm": float(thresh),
        "n_points": NINE,
    }


def calibration_payload(*, homography, image_points, platform_points,
                        frame_width: int, frame_height: int, rms_mm: float,
                        source: str = "console_nine_point") -> dict:
    """写出与 hand_eye.py 兼容、并带任务要求字段的 hand_eye.json 内容。"""
    fw, fh = int(frame_width), int(frame_height)
    rms = float(rms_mm)
    return {
        "name": "so-arm101-9point-eye-to-hand",
        "source": source,
        "mapping": "image_to_platform",
        "unit": "mm",
        "undistorted": False,
        "image_size": [fw, fh],
        "frame_width": fw,
        "frame_height": fh,
        "reprojection_error": rms,
        "reprojection_error_mm": rms,
        "homography": homography,
        "image_points": [[float(p[0]), float(p[1])] for p in image_points],
        "platform_points": [[float(p[0]), float(p[1])] for p in platform_points],
    }


def make_synthetic_circle_grid(cols: int = DEFAULT_COLS, rows: int = DEFAULT_ROWS,
                               width: int = 640, height: int = 480,
                               spacing: int = 40, radius: int = 10,
                               origin: tuple[int, int] | None = None) -> np.ndarray:
    """测试用：白底黑圆的对称点阵。"""
    cv2 = _require_cv2()
    img = np.full((int(height), int(width), 3), 255, dtype=np.uint8)
    if origin is None:
        origin = (
            max(20, (width - (cols - 1) * spacing) // 2),
            max(20, (height - (rows - 1) * spacing) // 2),
        )
    for r in range(int(rows)):
        for c in range(int(cols)):
            center = (int(origin[0] + c * spacing), int(origin[1] + r * spacing))
            cv2.circle(img, center, int(radius), (0, 0, 0), -1, cv2.LINE_AA)
    return img
