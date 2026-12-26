"""在 RGB 图中框选空白桌面，保存放置区在 Base 下的边界与高度。"""

import json

import numpy as np

from .locate import color_rays, fit_plane, points_in_base
from .observe import observe
from ..robot.ora_model import OUTPUT


def _zones():
    path = OUTPUT / "zones.json"
    return json.loads(path.read_text()) if path.exists() else {}


def get_zone(name):
    zones = _zones()
    if name not in zones:
        raise ValueError(f"尚未登记放置区 {name}")
    return zones[name]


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
    plane, threshold = fit_plane(xyz, np.ones(len(xyz), dtype=bool))

    # 像素坐标表示像素中心，半开框的外边界在两像素中心之间。
    corners = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]]) - 0.5
    uv = np.vstack([corners.mean(axis=0), corners])
    rays = color_rays(obs["color_K"], obs["color_coeffs"], obs["color_distortion_model"], uv)
    base = obs["T_base_color"]
    origin = base[:3, 3] * 1000
    directions = rays @ base[:3, :3].T
    a, b, c = plane
    normal = np.array([-a, -b, 1])
    distance = (c - origin @ normal) / (directions @ normal)
    if not np.all(np.isfinite(distance) & (distance > 0)):
        raise ValueError("放置区超出可见桌面，请重新框选")
    points = origin + distance[:, None] * directions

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
