"""抓取末段的碰撞检查。坐标和距离均为 Base 下的毫米值。"""

import numpy as np
from scipy.spatial import cKDTree

from .cartesian import batch_frames
from .e05 import FLANGE
from .ora_model import collision_spheres, gripper_mount, self_collision_ignore

TABLE_BAND_MM = 1.5


def above_table(xyz, plane):
    """相对登记桌面的高度，分割器械和判断上方障碍共用同一界限。"""
    return xyz[:, 2] > xyz[:, :2] @ plane[:2] + plane[2] + TABLE_BAND_MM


def finger_clearance(arm, tcp, opening, travel, target, others):
    """指尖沿 Base Z 下降，只有闭合时才允许两指内侧接触目标。"""
    jaw = arm.config["gripper"]
    angle = np.radians(jaw["jaw_angle_deg"])
    closing = tcp[:3, :3] @ [np.cos(angle), np.sin(angle), 0]
    # 以实际预抓取末点为准。横向沿夹爪开合方向，竖直方向指向 Base +Z。
    closing = closing[:2] / np.linalg.norm(closing[:2])
    x, y = closing
    axes = np.array([[x, -y], [y, x]])
    center = tcp[:3, 3] * 1000
    tip = center[2] + arm.grasp[2, 3] * 1000 - jaw["total_height_mm"]
    body = center[2] + arm.grasp[2, 3] * 1000 - jaw["body_height_mm"]
    outer = opening / 2 + (jaw["open_outer_width_mm"] - arm.opening_mm(1000)) / 2
    half = jaw["finger_depth_mm"] / 2

    def local(cloud):
        across, along = ((cloud[:, :2] - center[:2]) @ axes).T
        return np.abs(across), np.abs(along), cloud[:, 2]

    # 规划末点相对竖直方向的偏差会改变指尖最低点及侧向占用。
    tilt = np.linalg.norm(tcp[:2, 2])
    margin = tilt * (jaw["total_height_mm"] - jaw["body_height_mm"])

    def fingers(cloud):
        a, b, z = local(cloud)
        base_radius = jaw["body_diameter_mm"] / 2
        near_body = (z >= body - base_radius * tilt) & (z <= body + jaw["body_height_mm"] + travel)
        if np.any(near_body & (a*a + b*b <= (base_radius + tilt * jaw["total_height_mm"])**2)):
            raise ValueError("夹爪本体与场景碰撞")
        overlap = (z >= tip - tilt * np.hypot(outer, half)) & (z <= body + margin + travel)
        return overlap & (b <= half + margin) & (a <= outer + margin)

    # 闭合与上提时，非目标物不能进入指间。
    if np.any(fingers(others)):
        raise ValueError("指尖路径或闭合区域内有桌面或其他物体")
    a, b, z = local(target)
    if np.any(fingers(target) & (a >= opening / 2 - margin)):
        raise ValueError("预张开时指尖会碰到器械")
    # 厚手柄的可见顶面可高于接触垫，实际接触发生在两侧。
    pad = (b <= jaw["pad_width_mm"] / 2) & (a < opening / 2)
    if not np.any(pad & (z >= center[2] - jaw["pad_height_mm"] / 2 + 1)):
        raise ValueError("接触垫未覆盖器械")


def check_arm(arm, frames, target, others):
    """沿同一条路径往返。下降时器械静止，上提时它跟随抓取中心。"""
    spheres = collision_spheres(arm)
    ignore = self_collision_ignore(spheres)
    frames["pgc_body"] = frames["pgc_fingers"] = frames[FLANGE] @ gripper_mount(arm)
    centers, radii, labels = [], [], []
    for link, balls in spheres.items():
        frame = frames[link]
        local = np.array([b["center"] for b in balls])
        centers.append(local @ frame[:, :3, :3].transpose(0, 2, 1) + frame[:, None, :3, 3])
        radii.extend(b["radius"] for b in balls)
        labels.extend([link] * len(balls))
    xyz = np.concatenate(centers, axis=1) * 1000
    r = np.array(radii) * 1000

    # 若两球初始间距大于两者全程最大位移之和，整段都不可能相交。
    reach = np.linalg.norm(xyz - xyz[0], axis=2).max(axis=0) + r
    i, j = np.triu_indices(len(labels), 1)
    near = np.linalg.norm(xyz[0, i] - xyz[0, j], axis=1) <= reach[i] + reach[j]
    for a, b in zip(i[near], j[near]):
        first, second = labels[a], labels[b]
        if first == second or second in ignore.get(first, ()):
            continue
        if np.any(np.linalg.norm(xyz[:, a] - xyz[:, b], axis=1) <= r[a] + r[b]):
            raise ValueError(f"抓取末段自碰撞 {first} 与 {second}")

    # 指尖和夹爪本体已按实际开口、外形单独检查。
    keep = ~np.isin(labels, ["pgc_body", "pgc_fingers"])
    centers, links = xyz[:, keep], np.array(labels)[keep]
    shift = frames["grasp_tcp"][:, :3, 3] * 1000
    held = centers - (shift - shift[-1])[:, None, :]
    for cloud, path, name in ((np.vstack((others, target)), centers, "场景"), (target, held, "提起的器械")):
        dist, _ = cKDTree(cloud).query(path, distance_upper_bound=np.nextafter(r.max(), np.inf))
        contact = dist <= r[keep]
        if path is centers:
            # 固定底座与安装台始终相接，提起的器械仍需检查底座。
            contact[:, links == "elfin_base"] = False
        hit = np.argwhere(contact)
        if len(hit):
            raise ValueError(f"抓取末段 {links[hit[0, 1]]} 与{name}碰撞")


def check_vertical(arm, descent, opening, target, others, *, plane=None):
    """用规划的真实关节角检查末段，升降轨迹互为逆序。"""
    frames = batch_frames(arm, descent["positions"])
    tcp = frames["grasp_tcp"]
    lift = (tcp[0, 2, 3] - tcp[-1, 2, 3]) * 1000
    finger_clearance(arm, tcp[-1], opening, lift, target, others)
    check_arm(arm, frames, target, others)

    # 桌面点仍参与上面的指尖和整臂检查。只有高出桌面的点可能挡住上提。
    if plane is not None:
        others = others[above_table(others, plane)]
    dist, idx = cKDTree(target[:, :2]).query(others[:, :2], distance_upper_bound=1.5)
    near = np.isfinite(dist)
    above = others[near, 2] - target[idx[near], 2]
    # 当前 D455 的 Z16 以 1 mm 为一档。同一档相邻像素转到 Base 后也会相差几微米。
    hit = (above > 0.5) & (above <= lift)
    if np.any(hit):
        gap = above[hit].min()
        raise ValueError(f"器械上提路径有其他物体，{hit.sum()} 个深度点，最近高出器械 {gap:.1f} mm")
    return tcp[-1]
