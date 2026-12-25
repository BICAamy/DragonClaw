"""E05-Pro 的基座、法兰、工具与相机坐标。4×4 变换的平移量统一用米。"""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "assets/robots/E05-Pro-FK"
URDF = ASSETS / "e05_pro_fk.urdf"
BASE = "elfin_base_link"
FLANGE = "elfin_end_link"
JOINTS = [f"elfin_joint{i}" for i in range(1, 7)]


def transform(xyz, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def pose(values):
    """控制箱 [X,Y,Z,Rx,Ry,Rz]（mm、°）转为变换矩阵。"""
    return transform(np.asarray(values[:3]) / 1000, Rotation.from_euler("xyz", values[3:], degrees=True))


def camera_matrix(config, key):
    matrix = np.array(config[key], dtype=float)
    if config["translation_unit"] == "mm":
        matrix[:3, 3] /= 1000
    elif config["translation_unit"] != "m":
        raise ValueError("相机平移单位应为 mm 或 m")
    return matrix


def load_yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


class E05:
    def __init__(self, calibration=ROOT / "configs/calib.yaml"):
        self.config = load_yaml(ROOT / "configs/e05_pro.yaml")
        self.calib = load_yaml(calibration)
        tool = self.calib["tool"]
        self.probe = pose(tool["ProbeTCP"])
        self.grasp = pose(tool["GraspTCP"])
        if not np.allclose(self.probe[:3, 3] - self.grasp[:3, 3], [0, 0, tool["L"] / 1000]):
            raise ValueError("当前标定要求针尖沿法兰 +Z 伸出 L，请核对两个 TCP")
        self.wrist = camera_matrix(self.calib["wrist"], "T_flange_wrist") if "wrist" in self.calib else None
        self.global_camera = camera_matrix(self.calib["global"], "T_base_global") if "global" in self.calib else None

        self.chain = []
        limits = {}
        for joint in ET.parse(URDF).findall("joint"):
            origin = joint.find("origin")
            xyz = np.fromstring(origin.get("xyz"), sep=" ")
            rpy = np.fromstring(origin.get("rpy"), sep=" ")
            offset = transform(xyz, Rotation.from_euler("xyz", rpy))
            axis = None
            if joint.get("type") == "revolute":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                limit = joint.find("limit")
                limits[joint.get("name")] = [float(limit.get(k)) for k in ("lower", "upper", "velocity")]
            self.chain.append((joint.find("parent").get("link"), joint.find("child").get("link"), offset, axis))
        if list(limits) != JOINTS:
            raise ValueError("URDF 关节顺序应为 elfin_joint1 到 elfin_joint6")
        self.lower, self.upper, self.rated_speed = np.array(list(limits.values())).T

    def frames(self, joints_rad):
        """从六个关节角计算各坐标系在 Base 下的位姿。"""
        q = iter(joints_rad)
        result = {BASE: np.eye(4)}
        for parent, link, offset, axis in self.chain:
            current = result[parent] @ offset
            if axis is not None:
                current[:3, :3] = current[:3, :3] @ Rotation.from_rotvec(axis * next(q)).as_matrix()
            result[link] = current
        flange = result[FLANGE]
        result["probe_tcp"] = flange @ self.probe
        result["grasp_tcp"] = flange @ self.grasp
        if self.wrist is not None:
            result["wrist_color"] = flange @ self.wrist
        if self.global_camera is not None:
            result["global_color"] = self.global_camera
        return result

    def point_in_base(self, camera, xyz_mm, joints_rad=None):
        """输入彩色相机坐标系的三维点，返回 Base 下的毫米坐标。"""
        if camera == "global":
            matrix = self.global_camera
            if matrix is None:
                raise ValueError("尚未标定全局相机，缺少 global.T_base_global")
        elif camera == "wrist":
            if self.wrist is None:
                raise ValueError("尚未标定腕部相机，缺少 wrist.T_flange_wrist")
            matrix = self.frames(joints_rad)["wrist_color"]
        else:
            raise ValueError("相机应为 wrist 或 global")
        return matrix[:3, :3] @ xyz_mm + matrix[:3, 3] * 1000

    def opening_mm(self, position):
        return float(np.interp(position, [0, 500, 1000], self.config["gripper"]["opening_mm"]))

    def compare(self, read_act_pos):
        """把 ReadActPos 的 UCS 与当前工具偏移各消去一次，统一比较法兰位姿。"""
        q = np.deg2rad(read_act_pos[:6])
        measured = pose(read_act_pos[18:24]) @ pose(read_act_pos[6:12]) @ np.linalg.inv(pose(read_act_pos[12:18]))
        return {"simulator": measured.tolist(), "planner": self.frames(q)[FLANGE].tolist()}
