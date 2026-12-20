"""用控制箱在 Base 坐标系下的两次读数，离线核对正运动学。"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
SAMPLES = json.loads((HERE / "readings.json").read_text(encoding="utf-8"))


def load_chain(path):
    # 厂家这份 Xacro 的关节参数只用到以下三个常量。
    xml = path.read_text(encoding="utf-8")
    for key, value in {"${PI}": np.pi, "${-PI}": -np.pi, "${PI/2}": np.pi / 2}.items():
        xml = xml.replace(key, str(value))
    joints = {j.find("child").get("link"): j for j in ET.fromstring(xml).findall("joint")}
    chain = []
    link = "elfin_end_link"
    while link != "elfin_base_link":
        joint = joints[link]
        chain.append(joint)
        link = joint.find("parent").get("link")
    return chain[::-1]


def forward(chain, angles, tool):
    """返回基座下的 TCP 位置（mm）和旋转。"""
    position = np.zeros(3)
    rotation = Rotation.identity()
    q = iter(np.deg2rad(angles))
    for joint in chain:
        origin = joint.find("origin")
        position += rotation.apply(np.fromstring(origin.get("xyz"), sep=" ") * 1000)
        rotation *= Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
        if joint.get("type") == "revolute":
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            rotation *= Rotation.from_rotvec(axis * next(q))
    position += rotation.apply(tool[:3])
    rotation *= Rotation.from_euler("xyz", tool[3:], degrees=True)
    return position, rotation


if __name__ == "__main__":
    models = {"厂家原版": load_chain(HERE / "source/elfin5.urdf.xacro"),
              "力控适配": load_chain(HERE / "e05_pro_fk.urdf")}
    for row in SAMPLES:
        label, angles, tool, measured = row["name"], row["joints_deg"], row["tool"], row["tcp_pose"]
        print(f"\n{label}    控制箱 XYZ（mm） {measured[:3]}")
        actual = Rotation.from_euler("xyz", measured[3:], degrees=True)
        for name, chain in models.items():
            pos, rot = forward(chain, angles, tool)
            ucs = Rotation.from_euler("xyz", row["ucs"][3:], degrees=True).inv()
            pos, rot = ucs.apply(pos - row["ucs"][:3]), ucs * rot
            distance = np.linalg.norm(pos - measured[:3])
            angle = np.rad2deg((actual.inv() * rot).magnitude())
            print(f"{name}    XYZ（mm） {pos.round(4)}    位置差 {distance:.4f} mm    姿态差 {angle:.6f}°")
