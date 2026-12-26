"""从同一帧 RGB-D 选择平放器械的抓取截面，规划并执行抓取。"""

import json
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .locate import locate_points, points_in_base, span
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


def select_section(arm, obs, target, points, others, cfg, profile):
    """沿长轴查找能被两指夹住的截面，优先选中部有足够厚度的位置。"""
    jaw = arm.config["gripper"]
    yaw = target["yaw_deg"]
    if yaw is None:
        raise ValueError("器械长轴不明显，请框住可夹持的直杆或手柄")
    rz = downward_yaw(yaw, jaw["jaw_angle_deg"], obs["T_base_grasp"])
    uv, xyz, height = points
    angle = np.radians(yaw)
    axis = np.array([np.cos(angle), np.sin(angle)])
    side = np.array([-axis[1], axis[0]])
    center = np.array(target["center_xy_mm"])
    along, across = ((xyz[:, :2] - center) @ np.column_stack((axis, side))).T
    half = jaw["pad_width_mm"] / 2
    tip = jaw["total_height_mm"] - arm.grasp[2, 3] * 1000
    max_open = arm.opening_mm(1000)
    candidates = []
    steps = int(target["length_mm"] * 0.4 / half)
    for offset in np.arange(-steps, steps + 1) * half:
        strip = np.abs(along - offset) <= half
        if strip.sum() < 6 or np.ptp(along[strip]) < half:
            continue
        # 单列深度点只有长度，无法测出两指之间的宽度。
        if span(uv[strip])[0] < 1:
            continue
        lo, hi = np.percentile(across[strip], [1, 99])
        width = hi - lo
        opening = profile.get("opening_mm", min(max_open, width + 2 * cfg["clearance_mm"]))
        if not width < opening <= max_open:
            continue
        xy = center + axis * offset + side * ((lo + hi) / 2)
        # 接触垫覆盖杆身，两侧指尖距桌面留出间隙。
        table = np.median(xyz[strip, 2] - height[strip])
        h = np.percentile(height[strip], 75)
        z = max(h / 2, tip + cfg["table_gap_mm"])
        overlap = min(h, z + jaw["pad_height_mm"] / 2) - (z - jaw["pad_height_mm"] / 2)
        if overlap < 1:
            continue
        position = math.ceil(np.interp(opening, jaw["opening_mm"], [0, 500, 1000]))
        goal = [float(xy[0]), float(xy[1]), float(table + z), 180, 0, rz]
        score = min(overlap, half) - half * abs(offset) / target["length_mm"]
        candidates.append((score, goal, position, float(width)))

    reason = "没有能容纳两指的抓取截面，请换到较厚的杆身或手柄"
    for _, goal, position, width in sorted(candidates, reverse=True):
        opening = arm.opening_mm(position)
        near = np.max(np.abs(others[:, :2] - goal[:2]), axis=1) < 40
        try:
            finger_clearance(arm, pose(goal), opening, cfg["lift_mm"], xyz, others[near])
        except ValueError as error:
            reason = str(error)
            continue
        return goal, position, width
    raise ValueError(reason)


def grasp(object_id, *, view="wrist", observation=None, bbox=None, detections=None,
          table=None, class_id=None, plan_only=False):
    """框选或按模块 A 的实例 ID 抓取。plan_only=True 只规划，不向 Mac 下发运动。"""
    obs, target, points = locate_points(object_id, view=view, observation=observation,
                                         bbox=bbox, detections=detections, table=table)
    if target["source"] != "depth":
        raise ValueError("已定位彩色轮廓，抓取还需要实测杆身和夹持处的宽度、高度，请拉开拍摄距离后重拍")
    if not obs["gripper_initialized"] or obs["gripper_status"] != 1:
        raise ValueError("抓取需要已初始化、空载且静止的夹爪")
    arm = E05()
    class_id, cfg, profile = settings(class_id or target.get("class_id"), target["class_probs"])
    uv, xyz, height = points
    others = surroundings(obs, uv)
    goal, position, width = select_section(arm, obs, target, points, others, cfg, profile)
    command = {"position": position, "force": profile["force"], "speed": profile["speed"]}
    opening = arm.opening_mm(position)
    above = goal.copy()
    above[2] += cfg["lift_mm"]
    print("抓取中心 Base 位姿（mm、°）", *np.round(goal, 3))
    print(f"抓取处宽约 {width:.1f} mm，预张开 {opening:.1f} mm，夹持力 {command['force']}%", flush=True)

    approach, directory = ora_plan.plan(arm, scene=obs["scene"], goal=above)
    start = approach["trajectory"]["positions"][-1]
    dz = goal[2] - arm.frames(start)["grasp_tcp"][2, 3] * 1000
    descent = vertical(arm, start, dz, cfg["vertical_speed_mm_s"])
    lift = {**descent, "positions": descent["positions"][::-1]}
    tcp = check_vertical(arm, descent, opening, xyz, others)
    print(f"下降和上提检查通过，各 {len(descent['positions'])} 点，行程 {-dz:.2f} mm", flush=True)

    result = {
        "object_id": target["object_id"], "class_id": class_id, "scene": str(obs["scene"]),
        "plan_id": directory.name, "status": "planned", "grasp_pose": goal,
        "yaw_deg": target["yaw_deg"], "center_xy_mm": target["center_xy_mm"],
        "width_mm": width, "preopen_mm": opening,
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
    bottom = xyz.copy()
    bottom[:, 2] -= height
    relative = xyz - tcp[:3, 3] * 1000
    np.savez_compressed(directory / "contact.npz", dt_s=descent["dt_s"], descent_rad=descent["positions"],
                        target_tcp_mm=relative @ tcp[:3, :3], target_uv=uv,
                        bottom_tcp_mm=(bottom - tcp[:3, 3] * 1000) @ tcp[:3, :3])
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    if not plan_only:
        if result["status"] == "grasped":
            HELD.write_text(directory.name)
        else:
            HELD.unlink(missing_ok=True)
    return result
