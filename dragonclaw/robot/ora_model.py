"""生成 E05-Pro 的 ORA 规划模型，离线复核两组控制箱读数。"""

import argparse
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .e05 import ASSETS, BASE, E05, FLANGE, JOINTS, ROOT, URDF, load_yaml

OUTPUT = ROOT / "data/ora/e05_pro"
HELD = OUTPUT / "held.txt"
ROBOT = "e05_pro"
TOOL = "grasp_tcp"


def collision_spheres(arm):
    """用各连杆局部坐标生成球心和半径。指尖以开合及安装方向的包络建模。"""
    rows = load_yaml(ASSETS / "spheres_mm.yaml")
    jaw = arm.config["gripper"]
    height = jaw["body_height_mm"]
    radius = jaw["body_diameter_mm"] / 2
    rows["pgc_body"] = [[0, 0, z, math.hypot(radius, height / 6)]
                        for z in np.linspace(height / 6, 5 * height / 6, 3)]
    depth = jaw["total_height_mm"] - height
    outer = math.hypot(jaw["open_outer_width_mm"] / 2, jaw["finger_depth_mm"] / 2)
    # 以同心圆上的球覆盖指尖扫过的区域，不假设两指沿法兰 X 或 Y 开合。
    ring = outer * 0.68
    edge = math.hypot(outer - ring * math.cos(math.pi / 10), ring * math.sin(math.pi / 10))
    rows["pgc_fingers"] = []
    for z in (height + depth / 4, height + depth * 3 / 4):
        rows["pgc_fingers"].append([0, 0, z, math.hypot(outer / 2, depth / 4)])
        for a in np.arange(10) * math.pi / 5:
            rows["pgc_fingers"].append([ring * math.cos(a), ring * math.sin(a), z, math.hypot(edge, depth / 4)])

    if arm.wrist is not None:
        wrist = arm.config["wrist"]
        x, y, z = wrist["center_mm"]
        w, h, d = wrist["dimensions_mm"]
        r = math.hypot(w / 10, h / 2, d / 2)
        rows["wrist_color"] = [[x + i * w / 5, y, z, r] for i in range(-2, 3)]
    return {name: [{"center": [round(float(v) / 1000, 7) for v in xyz], "radius": round(r / 1000, 7)}
                   for *xyz, r in balls] for name, balls in rows.items()}


def gripper_mount(arm):
    mount = np.eye(4)
    mount[:2, 3] = arm.grasp[:2, 3]
    return mount


def write_urdf(arm, spheres, path):
    tree = ET.parse(URDF)
    robot = tree.getroot()
    robot.set("name", ROBOT)
    # 保留原 URDF 的额定参数，只在规划副本中使用项目速度。
    speed = math.radians(arm.config["planning"]["speed_deg_s"])
    for limit in robot.findall("joint/limit"):
        limit.set("velocity", str(min(speed, float(limit.get("velocity")))))
        # 原文件 effort=0 导致 cuRobo 上下限相等。仅供 load_dynamics=False 的解析占位。
        if float(limit.get("effort")) == 0:
            limit.set("effort", "1")
    mount = gripper_mount(arm)
    for name, offset in (("pgc_body", mount), ("pgc_fingers", mount),
                         (TOOL, arm.grasp), ("wrist_color", arm.wrist)):
        if offset is None:
            continue
        ET.SubElement(robot, "link", name=name)
        joint = ET.SubElement(robot, "joint", name=name + "_joint", type="fixed")
        ET.SubElement(joint, "parent", link=FLANGE)
        ET.SubElement(joint, "child", link=name)
        rpy = Rotation.from_matrix(offset[:3, :3]).as_euler("xyz")
        ET.SubElement(joint, "origin", xyz=" ".join(map(str, offset[:3, 3])), rpy=" ".join(map(str, rpy)))
    for name, balls in spheres.items():
        link = robot.find(f"link[@name='{name}']")
        for ball in balls:
            collision = ET.SubElement(link, "collision")
            ET.SubElement(collision, "origin", xyz=" ".join(map(str, ball["center"])))
            ET.SubElement(ET.SubElement(collision, "geometry"), "sphere", radius=str(ball["radius"]))
    ET.indent(tree)
    tree.write(path, encoding="utf-8", xml_declaration=True)


def self_collision_ignore(spheres):
    # 顺序为底座、J1 至 J6、夹爪本体、指尖、腕部相机。相邻连杆和刚性连接件不互检。
    body = ["elfin_base"] + [f"elfin_link{i}" for i in range(1, 7)]
    hand = [body[-1], "pgc_body", "pgc_fingers"]
    if "wrist_color" in spheres:
        hand.append("wrist_color")
    ignore = {a: [b] for a, b in zip(body, body[1:])}
    ignore.update({name: hand[i + 1:] for i, name in enumerate(hand[:-1])})
    return ignore


def export(arm, output=OUTPUT, *, payload=None):
    """cuRobo V2 读取绝对路径，因此在运行规划的机器上生成。"""
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    spheres = collision_spheres(arm)
    if payload:
        # 把器械固定到已有指尖连杆。cuRobo 规划和逐点复查都使用这次抓取的形状。
        offset = np.linalg.inv(gripper_mount(arm)) @ arm.grasp
        for ball in payload:
            center = offset[:3, :3] @ ball["center"] + offset[:3, 3]
            spheres["pgc_fingers"].append({"center": center.tolist(), "radius": float(ball["radius"])})
    path = output / "e05_pro.urdf"
    write_urdf(arm, spheres, path)
    links = list(spheres)
    ignore = self_collision_ignore(spheres)
    plan = arm.config["planning"]
    cspace = {
        "joint_names": JOINTS,
        "default_joint_position": np.deg2rad(readings()[0]["joints_deg"]).tolist(),
        "cspace_distance_weight": [1.0] * 6, "null_space_weight": [1.0] * 6,
        "max_acceleration": [math.radians(plan["acceleration_deg_s2"])] * 6,
        "max_jerk": [math.radians(plan["jerk_deg_s3"])] * 6,
    }
    kin = {"format_version": 2.0, "urdf_path": str(path), "base_link": BASE,
           "tool_frames": [TOOL], "collision_link_names": links, "collision_spheres": spheres,
           "collision_sphere_buffer": 0.0, "self_collision_ignore": ignore,
           "self_collision_buffer": {}, "cspace": cspace}
    config = {"robot_cfg": {"kinematics": kin}, "load_dynamics": False}
    model = output / "robot.yml"
    model.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return model


def readings():
    return json.loads((ASSETS / "readings.json").read_text(encoding="utf-8"))


def parity_samples(arm):
    samples = []
    for row in readings():
        actual = arm.compare(row["joints_deg"] + row["tcp_pose"] + row["tool"] + row["ucs"])
        samples.append({"joints": np.deg2rad(row["joints_deg"]).tolist(),
                        **{k: (np.array(t) @ arm.grasp).tolist() for k, t in actual.items()}})
    return samples


def fixture(arm, samples):
    """按 ORA 的 FK 样本格式，把基座固定旋转并入 J1，把法兰和抓取偏移并入 tool。"""
    chain = []
    fixed = np.eye(4)
    for _, _, origin, axis in arm.chain:
        fixed = fixed @ origin
        if axis is not None:
            rpy = Rotation.from_matrix(fixed[:3, :3]).as_euler("xyz")
            chain.append({"xyz": fixed[:3, 3].tolist(), "rpy": rpy.tolist(), "axis": axis.tolist()})
            fixed = np.eye(4)
    return {"robot": ROBOT, "link": TOOL, "frame": BASE, "samples": samples, "chain": chain,
            "tool": (fixed @ arm.grasp).tolist(),
            "source": "ReadActPos with tool and UCS removed vs local URDF FK, both transformed to GraspTCP"}


def check_ora(source, model, samples, tolerance):
    """把 ORA 的 Python 包复制到项目数据目录后注册机型，保留服务器的原始安装。"""
    runtime = model.parent / "runtime"
    shutil.copytree(source / "ora", runtime / "ora", dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns("node_modules", "__pycache__"))
    subprocess.run(["patch", "-s", "-p1", "-i", str(ROOT / "tools/ora/e05_pro.patch")],
                   cwd=runtime, check=True)
    sys.path.insert(0, str(runtime))
    from ora.environment.controllers import depth_world, fk_parity, motion_planner
    from ora.environment.planners.curobo_v2 import robots

    cfg = robots.robot_config(ROBOT, robots.robot_file(ROBOT, model), held_link="attached_object", held_slots=32)
    kin = cfg["robot_cfg"]["kinematics"]
    if (ROBOT not in motion_planner.IMPLEMENTATIONS["curobo_v2"].robots
            or ROBOT not in motion_planner.ROBOT_FILE_ROBOTS or ROBOT not in robots.ROBOT_FILE_ROBOTS):
        raise ValueError("ORA 未注册 e05_pro")
    depth_world.tool_from_hand(ROBOT)
    depth_world.world_parameters(depth_world.WORLD_MODEL, ROBOT)
    goal = np.asarray(samples[0]["planner"])
    motion_planner.validate_plan_request({
        "schema": motion_planner.PLAN_REQUEST_SCHEMA, "robot": ROBOT,
        "start": {"joint_names": kin["cspace"]["joint_names"], "joint_positions": samples[0]["joints"]},
        "goal": {"tool_frame": kin["tool_frames"][0],
                 "pose_base_xyzw": [*goal[:3, 3], *Rotation.from_matrix(goal[:3, :3]).as_quat()]},
        "world": {"model": "none"}, "held_object": {"source": "none"}, "constraints": [],
    })
    result = fk_parity.parity(samples, *tolerance)
    if not result["passed"]:
        raise ValueError(result)
    print("ORA 机型配置、规划请求格式、正运动学核对通过")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ora", type=Path, help="ORA v0.1.0 源码目录")
    args = parser.parse_args()
    arm = E05()
    samples = parity_samples(arm)
    plan = arm.config["planning"]
    tolerance = plan["fk_position_mm"] / 1000, math.radians(plan["fk_rotation_deg"])
    for sample in samples:
        a, b = (np.asarray(sample[key]) for key in ("simulator", "planner"))
        pos = np.linalg.norm(a[:3, 3] - b[:3, 3])
        angle = Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()
        print(f"抓取中心核对    位置差 {pos * 1000:.4f} mm    姿态差 {math.degrees(angle):.6f}°")
        if not (pos <= tolerance[0] and angle <= tolerance[1]):
            raise ValueError("关节角计算结果与控制箱读数不一致")
    model = export(arm)
    record = fixture(arm, samples)
    (model.parent / "fk_parity.json").write_text(json.dumps(record, indent=2), encoding="utf-8")
    print("规划模型", model)
    print("腕部相机", "已加载" if arm.wrist is not None else "待标定，未加入碰撞模型")
    print("全局相机", "已加载" if arm.global_camera is not None else "待标定")
    if args.ora:
        check_ora(args.ora, model, samples, tolerance)


if __name__ == "__main__":
    main()
