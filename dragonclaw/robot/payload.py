"""用抓取中心坐标系下的球列表示器械，复查搬运轨迹。"""

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist

from .cartesian import batch_frames
from .ora_model import collision_spheres


def payload_spheres(target_tcp_mm, bottom_tcp_mm):
    """沿各段主轴拆分，最多用 32 个球表示长杆和弯曲手柄。"""
    def section(columns):
        mid = columns.mean(axis=1)
        offset = mid - mid.mean(axis=0)
        _, axes = np.linalg.eigh(offset.T @ offset)
        along = offset @ axes[:, -1]
        return np.ptp(along), columns, along <= (along.min() + along.max()) / 2

    parts = [section(np.stack((target_tcp_mm, bottom_tcp_mm), axis=1))]
    while len(parts) < 32:
        i = max(range(len(parts)), key=lambda k: parts[k][0])
        length, columns, left = parts[i]
        if length <= 10:  # 每段沿主轴至多约 10 mm，直至槽位用完。
            break
        parts[i:i+1] = [section(columns[left]), section(columns[~left])]

    spheres = []
    for _, columns, _ in parts:
        # 同一球覆盖每根竖直线段的两个端点，也就覆盖了其间的整个厚度。
        points = columns.reshape(-1, 3) / 1000
        center = (points.min(axis=0) + points.max(axis=0)) / 2
        radius = np.linalg.norm(points - center, axis=1).max()
        spheres.append({"center": center.tolist(), "radius": float(radius)})
    return spheres


def _balls(spheres):
    centers = np.array([s["center"] for s in spheres])
    radii = np.array([s["radius"] for s in spheres])
    return centers, radii


def check_payload(arm, positions, spheres, others_mm):
    """复查每个关节点。场景在 Base 下用毫米，连杆和器械在抓取中心系下用米。"""
    frames = batch_frames(arm, positions)
    tcp = frames["grasp_tcp"]
    centers, radii = _balls(spheres)
    path = centers @ tcp[:, :3, :3].transpose(0, 2, 1) + tcp[:, None, :3, 3]
    tree = cKDTree(others_mm)
    dist, _ = tree.query(path * 1000, distance_upper_bound=np.nextafter(radii.max() * 1000, np.inf))
    if np.any(dist <= radii * 1000):
        raise ValueError("搬运时器械与场景碰撞")

    # 先排除够不到器械的连杆球，再计算剩余球对的精确距离。
    extent = (np.linalg.norm(centers, axis=1) + radii).max()
    for link, balls in collision_spheres(arm).items():
        if link in ("pgc_body", "pgc_fingers"):
            continue
        frame = frames[link]
        local, r = _balls(balls)
        xyz = local @ frame[:, :3, :3].transpose(0, 2, 1) + frame[:, None, :3, 3]
        relative = (xyz - tcp[:, None, :3, 3]) @ tcp[:, :3, :3]
        step, ball = np.nonzero(np.linalg.norm(relative, axis=2) <= extent + r)
        if np.any(cdist(relative[step, ball], centers) <= r[ball, None] + radii):
            raise ValueError(f"搬运时器械与 {link} 碰撞")
