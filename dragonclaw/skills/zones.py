"""在 RGB 图中框选空白桌面，保存放置区在 Base 下的边界与高度。"""

import json

import numpy as np

from .observe import observe
from .table import project_to_plane, read_table
from ..robot.ora_model import OUTPUT


def _zones():
    path = OUTPUT / "zones.json"
    return json.loads(path.read_text()) if path.exists() else {}


def get_zone(name):
    zones = _zones()
    if name not in zones:
        raise ValueError(f"尚未登记放置区 {name}")
    if not np.array_equal(zones[name]["plane"], read_table()):
        raise ValueError(f"放置区与当前登记的桌面不一致，请重新运行 python -m dragonclaw.skills zone {name}")
    return zones[name]


def register_zone(name, *, view="wrist", observation=None, bbox=None):
    """把 RGB 框的中心和四角投影到与抓取共用的 ChArUco 桌面。"""
    if name == "origin":
        raise ValueError("origin 代表抓取原位，请换一个放置区名称")
    plane = read_table()
    obs = observation if observation is not None else observe(view, select_bbox=bbox is None)
    if bbox is None:
        bbox = obs.get("bbox")
    if bbox is None:
        raise ValueError("请用 --bbox X1 Y1 X2 Y2 指定放置区")

    h, w = obs["rgb"].shape[:2]
    x1, y1, x2, y2 = np.clip(bbox, 0, [w, h, w, h]).astype(int).tolist()
    if x1 >= x2 or y1 >= y2:
        raise ValueError("请在图像内框选放置区")

    # 像素坐标表示像素中心，半开框的外边界在两像素中心之间。
    corners = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]]) - 0.5
    uv = np.vstack([corners.mean(axis=0), corners])
    points = project_to_plane(obs, uv, plane)

    zone = {
        "name": name, "scene": str(obs["scene"]), "bbox": [x1, y1, x2, y2],
        "center_mm": points[0].round(3).tolist(),
        "corners_xy_mm": points[1:, :2].round(3).tolist(), "plane": plane.tolist(),
        "table_threshold_mm": 1.5,  # 仅供放置路径检查时平滑桌面深度噪声
    }
    zones = _zones()
    zones[name] = zone
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "zones.json").write_text(json.dumps(zones, ensure_ascii=False, indent=2, allow_nan=False))
    return zone
