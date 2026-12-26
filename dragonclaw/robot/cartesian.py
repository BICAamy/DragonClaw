"""E05-Pro 抓取中心沿 Base Z 轴定姿直线运动。"""

import math

import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.spatial.transform import Rotation

from .e05 import BASE, FLANGE, JOINTS
from .send_commands import ANGULAR_ACCELERATION, ANGULAR_SPEED, TCP_ACCELERATION, TCP_SPEED, motion_time


def batch_frames(arm, rows):
    """与 E05.frames 相同，按轨迹点批量返回各连杆在 Base 下的变换（米）。"""
    rows = np.asarray(rows, dtype=float)
    joints = iter(rows.T)
    shape = (len(rows), 4, 4)
    frames = {BASE: np.broadcast_to(np.eye(4), shape)}
    for parent, link, offset, axis in arm.chain:
        frame = frames[parent] @ offset
        if axis is not None:
            rotation = Rotation.from_rotvec(next(joints)[:, None] * axis).as_matrix()
            frame[:, :3, :3] = frame[:, :3, :3] @ rotation
        frames[link] = frame
    flange = frames[FLANGE]
    frames["probe_tcp"] = flange @ arm.probe
    frames["grasp_tcp"] = flange @ arm.grasp
    if arm.wrist is not None:
        frames["wrist_color"] = flange @ arm.wrist
    if arm.global_camera is not None:
        frames["global_color"] = np.broadcast_to(arm.global_camera, shape)
    return frames


def _ik(arm, start, target):
    """从相邻点出发，用基座系几何雅可比迭代求解。"""
    q = start.copy()
    for _ in range(12):
        frames = arm.frames(q)
        tcp = frames["grasp_tcp"]
        angle = Rotation.from_matrix(target[:3, :3] @ tcp[:3, :3].T).as_rotvec()
        error = np.r_[target[:3, 3] - tcp[:3, 3], angle]
        if np.linalg.norm(error) < 1e-11:
            return q
        columns = []
        for _, link, _, axis in arm.chain:
            if axis is not None:
                z = frames[link][:3, :3] @ axis
                columns.append(np.r_[np.cross(z, tcp[:3, 3] - frames[link][:3, 3]), z])
        dq = np.linalg.lstsq(np.array(columns).T, error, rcond=1e-8)[0]
        q += dq / max(1, np.abs(dq).max() / 0.05)
    raise ValueError(f"竖直轨迹在 Z={target[2, 3] * 1000:.2f} mm 处无连续逆解")


def _stretch(values, dt, speed, acceleration, jerk=None):
    """按速度、加速度、加加速度峰值计算所需的时间伸长倍数。"""
    def peak(x):
        return np.abs(x).max() if jerk is not None else np.linalg.norm(x, axis=1).max()

    v = np.diff(values, axis=0) / dt
    a = np.diff(v, axis=0, prepend=0.0, append=0.0) / dt
    ratio = max(peak(v) / speed, math.sqrt(peak(a) / acceleration))
    if jerk is None:
        return ratio
    j = np.diff(a, axis=0, prepend=0.0, append=0.0) / dt
    return max(ratio, (peak(j) / jerk) ** (1 / 3))


def vertical(arm, start_rad, dz_mm, speed_mm_s):
    """从规划末点向上（正）或向下（负）移动，返回与 ORA 同格式的关节轨迹。"""
    plan = arm.config["planning"]
    dt = plan["period_s"]
    speed = min(speed_mm_s, TCP_SPEED)
    if speed <= 0:
        raise ValueError("竖直移动速度应大于 0 mm/s")
    start = np.asarray(start_rad, dtype=float)
    origin = arm.frames(start)["grasp_tcp"]
    target = origin.copy()
    # 空间上每隔至多 3 mm 求一次逆解，再沿样条按五次曲线起停。
    knots = np.linspace(0, 1, max(5, math.ceil(abs(dz_mm) / 3)) + 1)
    joints = [start]
    for s in knots[1:]:
        target[2, 3] = origin[2, 3] + s * dz_mm / 1000
        joints.append(_ik(arm, joints[-1], target))
    path = make_interp_spline(knots, joints, k=5)

    ticks = max(1, math.ceil(motion_time(abs(dz_mm), speed, TCP_ACCELERATION) / dt))
    while ticks * dt <= plan["max_duration_s"]:
        u = np.linspace(0, 1, ticks + 1)
        s = u**3 * (10 + u * (6 * u - 15))
        rows = path(s)
        if np.any((rows < arm.lower) | (rows > arm.upper)):
            raise ValueError("竖直轨迹超出关节范围")
        tcp = batch_frames(arm, rows)["grasp_tcp"]
        xyz = (tcp[:, :3, 3] - origin[:3, 3]) * 1000
        angles = np.rad2deg(Rotation.from_matrix(tcp[:, :3, :3] @ origin[:3, :3].T).as_rotvec())
        error = xyz - s[:, None] * [0, 0, dz_mm]
        if np.linalg.norm(error, axis=1).max() > 0.01 or np.linalg.norm(angles, axis=1).max() > 0.001:
            raise ValueError("竖直轨迹偏离目标直线或姿态")
        ratio = max(
            _stretch(np.rad2deg(rows), dt, plan["speed_deg_s"], plan["acceleration_deg_s2"], plan["jerk_deg_s3"]),
            _stretch(xyz, dt, speed, TCP_ACCELERATION),
            _stretch(angles, dt, ANGULAR_SPEED, ANGULAR_ACCELERATION),
        )
        if ratio <= 1:
            return {"joint_names": JOINTS, "positions": rows.tolist(), "dt_s": dt}
        ticks = math.ceil(ticks * ratio)
    raise ValueError("竖直轨迹超出单段规划时长")
