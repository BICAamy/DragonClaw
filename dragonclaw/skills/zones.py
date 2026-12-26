"""在 RGB 图中框选空白桌面，保存放置区在 Base 下的边界与高度。"""

import json

import numpy as np

from .observe import observe
from .table import points_in_base, project_to_plane
from ..robot.ora_model import OUTPUT


def _zones():
    path = OUTPUT / "zones.json"
    return json.loads(path.read_text()) if path.exists() else {}


def get_zone(name):
    zones = _zones()
    if name not in zones:
        raise ValueError(f"尚未登记放置区 {name}")
    return zones[name]


def fit_plane(xyz):
    """在指定区域拟合桌面 z=ax+by+c，返回平面参数和深度噪声阈值。"""
    if len(xyz) < 12:
        raise ValueError("没有足够的桌面深度，请让画面带上平整桌面")
    xy1 = np.column_stack((xyz[:, :2], np.ones(len(xyz))))
    z = xyz[:, 2]
    plane = [0, 0, np.median(z)]
    for _ in range(4):
        residual = np.abs(z - xy1 @ plane)
        noise = 1.4826 * np.median(residual)
        keep = np.flatnonzero(residual <= max(1.5, 3 * noise))
        plane, _, rank, _ = np.linalg.lstsq(xy1[keep], z[keep], rcond=None)
        if rank < 3:
            raise ValueError("有效深度点无法确定桌面平面，请重新框选")
    return plane, max(1.5, 3 * noise)


def register_zone(name, *, view="wrist", observation=None, bbox=None):
    """框内有效深度拟合桌面，用中心及四角的射线与桌面求交。"""
    if name == "origin":
        raise ValueError("origin 代表抓取原位，请换一个放置区名称")
    obs = observation if observation is not None else observe(view, select_bbox=bbox is None)
    if bbox is None:
        bbox = obs.get("bbox")
    if bbox is None:
        raise ValueError("请用 --bbox X1 Y1 X2 Y2 指定放置区")

    depth = obs["aligned_depth_m"]
    h, w = depth.shape
    x1, y1, x2, y2 = np.clip(bbox, 0, [w, h, w, h]).astype(int).tolist()
    crop = depth[y1:y2, x1:x2]
    v, u = np.nonzero(np.isfinite(crop) & (crop > 0))
    xyz = points_in_base(obs, np.column_stack((u + x1, v + y1)), crop[v, u])
    plane, threshold = fit_plane(xyz)

    # 像素坐标表示像素中心，半开框的外边界在两像素中心之间。
    corners = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]]) - 0.5
    uv = np.vstack([corners.mean(axis=0), corners])
    points = project_to_plane(obs, uv, plane)

    zone = {
        "name": name, "scene": str(obs["scene"]), "bbox": [x1, y1, x2, y2],
        "center_mm": points[0].round(3).tolist(),
        "corners_xy_mm": points[1:, :2].round(3).tolist(), "plane": plane.tolist(),
        "table_threshold_mm": float(threshold),
    }
    zones = _zones()
    zones[name] = zone
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "zones.json").write_text(json.dumps(zones, ensure_ascii=False, indent=2, allow_nan=False))
    return zone
