"""用腕部彩色相机和 ChArUco 板登记桌面，坐标系为 Base，单位 mm。"""

import json
from types import SimpleNamespace

import cv2
import numpy as np

from ..calib.charuco import make_board
from ..robot.e05 import ROOT, load_yaml
from ..robot.ora_model import OUTPUT
from .observe import observe


def color_rays(K, coeffs, distortion_model, uv):
    """从彩色像素得到相机坐标系下 Z=1 的射线。"""
    rays = np.ones((len(uv), 3))
    rays[:, :2] = (uv - K[:2, 2]) / K.diagonal()[:2]
    if np.any(coeffs):
        # 与手眼标定所用的 RealSense 反投影一致。
        inverse = distortion_model.endswith("inverse_brown_conrady")
        k1, k2, p1, p2, k3 = coeffs
        a, b = rays[:, :2].T
        x, y = a, b
        for _ in range(5):
            r2 = x*x + y*y
            f = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
            if inverse:
                x, y = x*f, y*f
            dx = 2*p1*x*y + p2*(r2 + 2*x*x)
            dy = 2*p2*x*y + p1*(r2 + 2*y*y)
            x, y = (a - dx) / f, (b - dy) / f
        rays[:, 0], rays[:, 1] = x, y
    return rays


def points_in_base(obs, uv, depth_m):
    """彩色像素及对应的 Z16 深度（米）转为 Base 三维点（毫米）。"""
    rays = color_rays(obs["color_K"], obs["color_coeffs"], obs["color_distortion_model"], uv)

    # rs.align 改了像素位置，深度值仍沿原深度相机的 Z 轴。
    cd = obs["T_color_depth"]
    z_axis = cd[:3, 2]
    z_color = (depth_m + cd[:3, 3] @ z_axis) / (rays @ z_axis)
    base = obs["T_base_color"]
    return ((rays * z_color[:, None]) @ base[:3, :3].T + base[:3, 3]) * 1000


def project_to_plane(obs, uv, plane):
    """彩色像素射线与 z = ax + by + c 的交点。"""
    rays = color_rays(obs["color_K"], obs["color_coeffs"], obs["color_distortion_model"], uv)
    base = obs["T_base_color"]
    origin = base[:3, 3] * 1000
    directions = rays @ base[:3, :3].T
    a, b, c = plane
    normal = np.array([-a, -b, 1])
    distance = (c - origin @ normal) / (directions @ normal)
    if not np.all(np.isfinite(distance) & (distance > 0)):
        raise ValueError("画框范围超出可见桌面")
    return origin + distance[:, None] * directions


def board_plane(obs, board):
    """用标定板的真实格长求相机到板面的距离，再把板面转到 Base。"""
    gray = cv2.cvtColor(obs["rgb"], cv2.COLOR_RGB2GRAY)
    corners, ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(gray)
    if ids is None or len(ids) < 6 or board.checkCharucoCornersCollinear(ids):
        raise ValueError("请让腕部相机看清完整的 7×5 ChArUco 板")
    obj, uv = board.matchImagePoints(corners, ids)
    obj = obj.reshape(-1, 3).astype(float)
    K = obs["color_K"]
    rays = color_rays(K, obs["color_coeffs"], obs["color_distortion_model"], uv.reshape(-1, 2))
    pixels = rays[:, :2] * K.diagonal()[:2] + K[:2, 2]
    ok, rotation, translation = cv2.solvePnP(obj, pixels, K, None)
    if not ok:
        raise ValueError("无法求出标定板位姿")
    projected, _ = cv2.projectPoints(obj, rotation, translation, K, None)
    rms = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - pixels)**2, axis=1)))

    base = obs["T_base_color"]
    normal = base[:3, :3] @ cv2.Rodrigues(rotation)[0][:, 2]
    board_origin = base[:3, 3] * 1000 + base[:3, :3] @ translation.ravel()
    plane = np.r_[-normal[:2], normal @ board_origin] / normal[2]
    return {"plane": plane.tolist(), "corners": len(ids), "rms_px": float(rms)}


def register_table(observation=None):
    obs = observation if observation is not None else observe("wrist")
    params = load_yaml(ROOT / "configs/calib.yaml")["wrist"]["board"]
    result = board_plane(obs, make_board(SimpleNamespace(**params)))
    result.update(scene=str(obs["scene"]), board=params)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "table.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    return result


def read_table():
    path = OUTPUT / "table.json"
    if not path.exists():
        raise ValueError("请先运行 python -m dragonclaw.skills table 登记桌面")
    return np.array(json.loads(path.read_text())["plane"])
