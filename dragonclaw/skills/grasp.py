"""从 RGB 轮廓选择夹持段，用实测尺寸计算抓取位姿，深度用于碰撞检查。"""

from collections import Counter
import json
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .contact_pixels import contact_pixels
from .locate import geometry, locate_points
from .table import points_in_base, project_to_plane
from ..robot import bridge, ora_plan
from ..robot.cartesian import vertical
from ..robot.contact import check_vertical, finger_clearance
from ..robot.e05 import E05, ROOT, load_yaml, pose
from ..robot.ora_model import HELD


def settings(class_id, probs):
    cfg = load_yaml(ROOT / "configs/instruments.yaml")
    if class_id is None:
        if isinstance(probs, dict) and probs:
            class_id = max(probs, key=probs.get)
        elif probs is not None and len(probs) == 16:
            class_id = int(np.argmax(probs)) + 1
    if class_id is not None:
        class_id = str(class_id).zfill(2)
        if class_id not in cfg["classes"]:
            raise ValueError("器械类别应使用 D1 编号 01～16")
    return class_id, cfg, cfg["default"] | cfg["classes"].get(class_id, {})


def surroundings(obs, uv):
    depth = obs["aligned_depth_m"]
    keep = (depth > 0) & (depth < 2.5)
    keep[uv[:, 1], uv[:, 0]] = False
    v, u = np.nonzero(keep)
    return points_in_base(obs, np.column_stack((u, v)), depth[v, u])


def downward_yaw(yaw, jaw_angle, current):
    # Rx=180° 时法兰 XY 在桌面上的角度为 Rz - jaw_angle。两种相差 180° 的抓法选转动较小的。
    angles = (yaw + 90 + jaw_angle + np.array([0, 180])) % 360 - 180
    rotations = Rotation.from_euler("xyz", [[180, 0, a] for a in angles], degrees=True)
    turn = rotations.inv() * Rotation.from_matrix(current[:3, :3])
    return float(angles[turn.magnitude().argmin()])


def select_section(arm, obs, xy, plane, surface, others, cfg, profile):
    """沿 RGB 长轴逐段试夹，优先选靠近中间、与实测宽度相符的位置。"""
    jaw = arm.config["gripper"]
    center, yaw, length, _ = geometry(xy)
    if yaw is None:
        raise ValueError("器械长轴不明显，请框住可夹持的直杆或手柄")
    rz = downward_yaw(yaw, jaw["jaw_angle_deg"], obs["T_base_grasp"])
    angle = np.radians(yaw)
    axis = np.array([np.cos(angle), np.sin(angle)])
    side = np.array([-axis[1], axis[0]])
    along, across = ((xy - center) @ np.column_stack((axis, side))).T
    half = jaw["pad_width_mm"] / 2
    tip = jaw["total_height_mm"] - arm.grasp[2, 3] * 1000
    h = profile["height_mm"]
    # 宽度差在一个像素内时优先靠近中段，避免轮廓轻微变化就换一档抓取点。
    camera = obs["T_base_color"]
    middle = np.r_[center, center @ plane[:2] + plane[2] + h / 2]
    depth_mm = (middle - camera[:3, 3] * 1000) @ camera[:3, 2]
    pixel_mm = depth_mm / min(obs["color_K"].diagonal()[:2])
    z = max(h / 2, tip + cfg["table_gap_mm"])
    if h < z - jaw["pad_height_mm"] / 2 + 1:
        raise ValueError("夹持段太薄，指尖留出桌面间隙后接触垫无法夹住")
    max_open = arm.opening_mm(1000)
    candidates = []
    steps = int(length * 0.4 / half)
    for offset in np.arange(-steps, steps + 1) * half:
        strip = np.abs(along - offset) <= half
        if strip.sum() < 6 or np.ptp(along[strip]) < half:
            continue
        lo, hi = np.percentile(across[strip], [1, 99])
        visual = hi - lo
        width = profile.get("width_mm", visual)
        opening = profile.get("opening_mm", min(max_open, width + 2 * cfg["clearance_mm"]))
        if not 0 < visual < opening <= max_open or width >= opening:
            continue
        mid = (lo + hi) / 2
        if not np.any(np.abs(across[strip] - mid) <= max(1, width / 4)):
            continue
        x, y = center + axis * offset + side * mid
        table_z = plane[0] * x + plane[1] * y + plane[2]
        position = math.ceil(np.interp(opening, jaw["opening_mm"], [0, 500, 1000]))
        goal = [float(x), float(y), float(table_z + z), 180, 0, rz]
        score = abs(offset) / length + max(0, abs(visual - width) - pixel_mm) / width
        candidates.append((score, goal, position, float(width)))

    # E05-Pro 在零位时两臂向上伸直。用肩轴到腕心的长度筛选抓取段，避开够不到的中点。
    zero = arm.frames(np.zeros(6))
    shoulder = np.array([0, 0, zero["elfin_link2"][2, 3]])
    wrist = zero["elfin_link5"][:, 3]
    reach = wrist[2] - shoulder[2]
    wrist_in_tcp = np.linalg.solve(zero["grasp_tcp"], wrist)
    lift = np.array([0, 0, cfg["lift_mm"] / 1000])
    reasons = Counter()
    for _, goal, position, width in sorted(candidates):
        tcp = pose(goal)
        delta = tcp[:3] @ wrist_in_tcp - shoulder
        if max(np.linalg.norm(delta), np.linalg.norm(delta + lift)) > reach:
            reasons["超出竖直抓取范围"] += 1
            continue
        opening = arm.opening_mm(position)
        near = np.max(np.abs(others[:, :2] - goal[:2]), axis=1) < 40
        try:
            finger_clearance(arm, tcp, opening, cfg["lift_mm"], surface, others[near])
        except ValueError as error:
            reasons[str(error)] += 1
            continue
        return goal, position, width, center
    if reasons:
        raise ValueError("，".join(f"{n} 处{msg}" for msg, n in reasons.items()))
    raise ValueError("没有能容纳两指的抓取截面，请框住平放的杆身或手柄")


def grasp(object_id, *, view="wrist", observation=None, bbox=None, detections=None,
          table=None, class_id=None, width_mm=None, height_mm=None, plan_only=False):
    """按平放器械的夹持段宽高规划。命令行实测值优先于类别配置。"""
    obs, target, outline, mask = locate_points(object_id, view=view, observation=observation,
                                               bbox=bbox, detections=detections, table=table)
    if not obs["gripper_initialized"] or obs["gripper_status"] != 1:
        raise ValueError("抓取需要已初始化、空载且静止的夹爪")
    arm = E05()
    class_id, cfg, profile = settings(class_id or target.get("class_id"), target["class_probs"])
    if width_mm is not None:
        profile["width_mm"] = width_mm
    if height_mm is not None:
        profile["height_mm"] = height_mm
    if "height_mm" not in profile:
        raise ValueError("请用 --height-mm 指定平放夹持段的高度，或填写 configs/instruments.yaml")
    for key in ("width_mm", "height_mm"):
        if key in profile and not (np.isfinite(profile[key]) and profile[key] > 0):
            raise ValueError(f"{key} 应为正数，单位 mm")

    # 平放杆身的轮廓按截面中线高度投影，减小斜视造成的横向偏差。
    plane = np.asarray(target["table_plane"])
    h = profile["height_mm"]
    xy = project_to_plane(obs, outline, plane + [0, 0, h / 2])[:, :2]
    top = np.column_stack((xy, xy @ plane[:2] + plane[2] + h))

    # 实测点只参与碰撞检查。器械模型保留 RGB 外形和实拍到的突起。
    uv = contact_pixels(obs, target["bbox"], outline, plane, mask=mask)
    measured = points_in_base(obs, uv, obs["aligned_depth_m"][uv[:, 1], uv[:, 0]])
    surface = np.vstack((top, measured))
    others = surroundings(obs, uv)
    goal, position, width, center = select_section(arm, obs, xy, plane, surface, others, cfg, profile)
    command = {"position": position, "force": profile["force"], "speed": profile["speed"]}
    opening = arm.opening_mm(position)
    above = goal.copy()
    above[2] += cfg["lift_mm"]
    print("抓取中心 Base 位姿（mm、°）", *np.round(goal, 3))
    label = "实测宽" if "width_mm" in profile else "估计宽"
    print(f"夹持段{label} {width:.1f} mm，高 {h:.1f} mm，预张开 {opening:.1f} mm，夹持力 {command['force']}%", flush=True)

    approach, directory = ora_plan.plan(arm, scene=obs["scene"], goal=above)
    start = approach["trajectory"]["positions"][-1]
    dz = goal[2] - arm.frames(start)["grasp_tcp"][2, 3] * 1000
    descent = vertical(arm, start, dz, cfg["vertical_speed_mm_s"])
    lift = {**descent, "positions": descent["positions"][::-1]}
    tcp = check_vertical(arm, descent, opening, surface, others, plane=plane)
    print(f"下降和上提检查通过，各 {len(descent['positions'])} 点，行程 {-dz:.2f} mm", flush=True)

    result = {
        "object_id": target["object_id"], "class_id": class_id, "scene": str(obs["scene"]),
        "plan_id": directory.name, "status": "planned", "grasp_pose": goal,
        "yaw_deg": target["yaw_deg"], "center_xy_mm": center.round(3).tolist(), "table_plane": plane.tolist(),
        "width_mm": width, "height_mm": h, "preopen_mm": opening,
        "command": command, "lift_mm": -dz, "T_base_contact": tcp.tolist(),
    }
    path = directory / "grasp.json"
    if not plan_only:
        result.update(bridge.submit_grasp(approach, descent, lift, command))
        final = arm.frames(np.radians(result["joints_deg"]))["grasp_tcp"]
        result["T_base_grasp"] = final.tolist()
        # 夹紧点取下降停稳时的实测关节角，和提起后的末点分开记录。
        tcp = arm.frames(np.radians(result["segments"]["descent"]["joints_deg"]))["grasp_tcp"]
        result["T_base_contact"] = tcp.tolist()
    # 同时记录器械表面与桌面投影。放置时以器械底面为准，保留偏心抓取的真实偏移。
    bottom = surface.copy()
    bottom[:, 2] = bottom[:, :2] @ plane[:2] + plane[2]
    origin = tcp[:3, 3] * 1000
    np.savez_compressed(directory / "contact.npz", dt_s=descent["dt_s"], descent_rad=descent["positions"],
                        target_tcp_mm=(surface - origin) @ tcp[:3, :3], target_uv=uv,
                        measured_tcp_mm=(measured - origin) @ tcp[:3, :3],
                        bottom_tcp_mm=(bottom - origin) @ tcp[:3, :3])
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    if not plan_only:
        if result["status"] == "grasped":
            HELD.write_text(directory.name)
        else:
            HELD.unlink(missing_ok=True)
    return result
