"""将夹住的器械送到登记的平面区域，或沿抓取路径放回原位。"""

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

from .carry import base_points, carry_scene, holding_state, load_grasp, plan_carry, save_result
from .grasp import surroundings
from .observe import load_observation
from .zones import get_zone
from ..robot import bridge, ora_plan
from ..robot.cartesian import vertical
from ..robot.contact import check_vertical
from ..robot.e05 import E05, JOINTS, ROOT, load_yaml


def support_z(tcp, bottom, plane):
    """器械底面最先接触放置平面时，抓取中心的 Base Z（mm）。"""
    points = base_points(tcp, bottom)
    height = points[:, :2] @ plane[:2] + plane[2]
    return float(tcp[2, 3] * 1000 + np.max(height - points[:, 2]))


def smooth_table(zone, others):
    """只把放置区内、周围也是桌面的低矮噪点投回拟合平面。"""
    edges = ConvexHull(zone["corners_xy_mm"]).equations
    inside = np.all(others[:, :2] @ edges[:, :2].T + edges[:, 2] <= 0, axis=1)
    indices = np.flatnonzero(inside)
    points = others[indices]
    plane = zone["plane"]
    table = points[:, :2] @ plane[:2] + plane[2]
    dz = points[:, 2] - table
    # 限于桌面噪声范围。成片凸起和高点保留为障碍。
    limit = min(4.0, 1.5 * zone["table_threshold_mm"])
    near = np.flatnonzero((dz > 0) & (dz <= limit))
    if len(points) >= 9:
        distances, neighbors = cKDTree(points[:, :2]).query(points[near, :2], k=9)
        flat = near[(distances[:, -1] <= 6) & (np.median(dz[neighbors], axis=1) < 1.5)]
        others[indices[flat], 2] = table[flat]


def check_zone(zone, bottom, others, travel):
    """按整件器械的投影检查边界和放置路径，不只检查夹爪所在的一点。"""
    edges = ConvexHull(zone["corners_xy_mm"]).equations
    if np.any(bottom[:, :2] @ edges[:, :2].T + edges[:, 2] > 0):
        raise ValueError("器械伸出放置区，请沿器械长轴框出更大的空地")
    plane = zone["plane"]
    above = others[:, 2] - (others[:, :2] @ plane[:2] + plane[2])
    points = others[(above > 2) & (above <= travel)]
    distance, _ = cKDTree(bottom[:, :2]).query(points[:, :2], distance_upper_bound=2.5)
    if np.any(np.isfinite(distance)):
        raise ValueError("器械下方的放置区有障碍物")


def plan_place(arm, record, contact, zone, start_deg, opening, directory):
    original = np.array(record["T_base_contact"])
    surface, bottom = contact["target_tcp_mm"], contact["bottom_tcp_mm"]
    path = contact["descent_rad"]
    # 上提后直接原位放回，复用抓取时已规划的整段下降轨迹。
    if zone is None and np.allclose(start_deg, np.degrees(path[0]), atol=bridge.JOINT_TOL_DEG, rtol=0):
        carry = None
        descent = {"joint_names": JOINTS, "dt_s": float(contact["dt_s"]), "positions": path.tolist()}
        others = surroundings(load_observation(record["scene"]), contact["target_uv"])
    else:
        cameras, others = carry_scene(record, contact, zone)
        goal = original.copy()
        if zone:
            smooth_table(zone, others)
            # 对齐器械中心，保留实际抓取点相对于器械中心的偏移。
            offset = np.asarray(zone["center_mm"][:2]) - record["center_xy_mm"]
            goal[:2, 3] += offset / 1000
            goal[2, 3] = support_z(goal, bottom, zone["plane"]) / 1000
            check_zone(zone, base_points(goal, bottom), others, record["lift_mm"])
        goal[2, 3] += record["lift_mm"] / 1000
        carry = plan_carry(arm, np.radians(start_deg), goal, opening, directory, contact, cameras, others)
        rows = carry["trajectory"]["positions"]
        above = arm.frames(rows[-1])["grasp_tcp"]
        z = support_z(above, bottom, zone["plane"]) if zone else original[2, 3] * 1000
        speed = load_yaml(ROOT / "configs/instruments.yaml")["vertical_speed_mm_s"]
        descent = vertical(arm, rows[-1], z - above[2, 3] * 1000, speed)

    release = arm.frames(descent["positions"][-1])["grasp_tcp"]
    if zone:
        check_zone(zone, base_points(release, bottom), others, record["lift_mm"])
    # 下降时器械跟随抓取中心，松开后两指按抓取前的开口沿原路撤回。
    plane = zone["plane"] if zone else record.get("table_plane")
    check_vertical(arm, descent, record["preopen_mm"], base_points(release, surface), others, plane=plane)
    return carry, descent, release


def place(zone, *, plan_only=False, grasp_id=None):
    """place("origin") 放回原位，其他名称对应 register_zone 登记的放置区。"""
    area = None if zone == "origin" else get_zone(zone)
    record, contact = load_grasp(grasp_id, plan_only=plan_only)
    arm = E05()
    directory = ora_plan.new_directory()
    path = directory / "place.json"
    result = {"zone": zone, "object_id": record["object_id"], "plan_id": directory.name,
              "grasp_id": record["plan_id"]}
    print(f"放置 {record['object_id']} → {zone}，本次目录 {directory}", flush=True)
    state = holding_state(record, contact, plan_only)
    if state.get("status") == "dropped":
        return save_result(path, {**result, **state})
    start, opening = state["joints_deg"], state["opening_mm"]
    if opening >= record["preopen_mm"]:
        raise ValueError("当前夹持宽度已达到预张开宽度，请核对抓取记录")

    carry, descent, release = plan_place(arm, record, contact, area, start, opening, directory)
    retreat = {**descent, "positions": descent["positions"][::-1]}
    command = {k: record["command"][k] for k in ("position", "speed")}
    print("松爪时抓取中心 Base XYZ（mm）", *np.round(release[:3, 3] * 1000, 3))
    print(f"下降、撤回各 {len(descent['positions'])} 点，松开至 {record['preopen_mm']:.1f} mm", flush=True)
    result.update(status="planned", T_base_release=release.tolist(), command=command,
                  start_deg=np.asarray(start).tolist(), carry=carry is not None)
    np.savez_compressed(directory / "release.npz", descent_rad=descent["positions"], dt_s=descent["dt_s"])
    if not plan_only:
        result.update(bridge.submit_place(carry, descent, retreat, command))
    return save_result(path, result)
