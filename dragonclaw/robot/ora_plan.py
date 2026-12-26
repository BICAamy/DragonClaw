"""在服务器规划 E05-Pro 的空爪运动或带物搬运轨迹。"""

import argparse
from contextlib import closing
from datetime import datetime
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from .bridge import joint_targets
from .e05 import E05, JOINTS, ROOT, pose
from .ora_model import OUTPUT, ROBOT, TOOL, export, parity_samples, readings
from .send_commands import TCP_SPEED, TCP_ACCELERATION, ANGULAR_SPEED, ANGULAR_ACCELERATION

RUNTIME = ROOT.parent / "ora-runtime"
IDENTITY = [0, 0, 0, 0, 0, 0, 1]


def xyzw(frame):
    return [*frame[:3, 3], *Rotation.from_matrix(frame[:3, :3]).as_quat()]


def target_pose(start, goal, delta):
    """目标是 Base 下的抓取中心。相对移动保留起点朝向。"""
    if goal is not None:
        return pose(np.asarray(goal, dtype=float).reshape(6))
    target = start.copy()
    target[:3, 3] += np.asarray(delta, dtype=float).reshape(3) / 1000
    return target


def timing_spec(arm):
    cfg = arm.config["planning"]
    speed = math.radians(cfg["speed_deg_s"])
    accel = math.radians(cfg["acceleration_deg_s2"])
    jerk = math.radians(cfg["jerk_deg_s3"])
    caps = {
        "linear_m_s": TCP_SPEED / 1000, "linear_accel_m_s2": TCP_ACCELERATION / 1000,
        "angular_deg_s": ANGULAR_SPEED, "angular_accel_deg_s2": ANGULAR_ACCELERATION,
        "joint_speed_rad_s": speed, "joint_accel_rad_s2": accel,
    }
    return {
        "controlled_point": {"tool_frame": TOOL, "offset_xyzw": IDENTITY},
        "speed": {"speed": "explicit", "caps": caps, "slow_approaching": False, "slow_caps": None},
        "slow_approach": False, "tick_s": cfg["period_s"],
        "budget_ticks": round(cfg["max_duration_s"] / cfg["period_s"]), "cut_to_budget": False,
        "wrist": {"joint_index": 5, "limits_rad": [arm.lower[-1], arm.upper[-1]]},
        "limits": {"joint_velocity_rad_s": [speed] * 6, "joint_acceleration_rad_s2": [accel] * 6,
                   "joint_jerk_rad_s3": [jerk] * 6, "jerk_source": "configs/e05_pro.yaml"},
    }


def plan_request(arm, q, goal, world):
    from ora.environment.controllers import motion_planner as mp

    return mp.validate_plan_request({
        "schema": mp.PLAN_REQUEST_SCHEMA_V2, "robot": ROBOT,
        "start": {"joint_names": JOINTS, "joint_positions": q.tolist()},
        "goal": {"tool_frame": TOOL, "pose_base_xyzw": xyzw(goal)},
        "world": world, "held_object": {"source": "none"}, "constraints": [],
        "timing": timing_spec(arm),
    })


def planner(directory, world_model, robot_file):
    from ora.environment.controllers.motion_planner import MotionPlannerClient
    from ora.environment.controllers.motion_retime import TimingClient

    return MotionPlannerClient(
        implementation="curobo_v2", root=RUNTIME / "curobo",
        required_revision=(ROOT / "tools/ora/curobo.commit").read_text().strip(),
        python_executable=RUNTIME / "motion-gpu/bin/python", device="cuda:0",
        robot=ROBOT, robot_file=robot_file, world_model=world_model,
        output_root=directory, request_timeout_s=600,
        timing=TimingClient(RUNTIME / "motion-timing/bin/python", directory / "timing.stderr.log"),
    )


def check_fk(client, arm, q):
    """核对 GPU 真正载入的模型、两组实测抓取中心及本次起点。"""
    from ora.environment.controllers import depth_world, fk_parity

    samples = parity_samples(arm)
    samples.append({"joints": q.tolist(), "simulator": arm.frames(q)[TOOL]})
    poses = client.forward_kinematics([row["joints"] for row in samples])
    for row, actual in zip(samples, poses):
        row["planner"] = depth_world.pose_matrix(actual)
    cfg = arm.config["planning"]
    result = fk_parity.parity(samples, cfg["fk_position_mm"] / 1000, math.radians(cfg["fk_rotation_deg"]))
    if not result["passed"]:
        raise ValueError(f"cuRobo 抓取中心与实测或本地模型不一致 {result}")
    print("cuRobo 抓取中心核对通过", flush=True)


def collision_message(info):
    link = info.get("link")
    part = {"pgc_fingers": "指尖", "pgc_body": "夹爪本体", "wrist_color": "腕部相机"}.get(link, link)
    message = "自碰撞" if link == "self_collision" else f"{part or '机械臂'}与场景碰撞"
    if info.get("penetration_m") is not None:
        message += f"，模型重叠 {info['penetration_m'] * 1000:.2f} mm"
    return message


def failure_message(answer):
    """ORA 有时将目标碰撞归入 goal_unreachable，具体原因在逆解诊断中。"""
    diagnosis = (answer.get("detail") or {}).get("goal_diagnosis") or {}
    if diagnosis.get("cause") == "robot_in_collision":
        return collision_message(diagnosis)
    reason = answer["reason"]
    return {"goal_in_collision": "目标位姿发生碰撞",
            "goal_unreachable": "未找到可行逆解（goal_unreachable）"}.get(reason, reason)


def check_path(client, request, rows):
    """逐点复查自碰撞，以及深度图覆盖的环境障碍物。"""
    from ora.environment.controllers import motion_planner as mp

    for i in range(0, len(rows), mp.MAXIMUM_CHECK_ROWS):
        result = client.check_path({
            "schema": mp.CHECK_REQUEST_SCHEMA, "robot": ROBOT, "start": request["start"],
            "world": request["world"], "path": rows[i:i + mp.MAXIMUM_CHECK_ROWS],
            "allowed_links": [], "tolerance_m": 0.0,
        })
        if result["status"] == "blocked":
            raise ValueError(f"轨迹第 {i + result['first_blocked_row'] + 1} 点，{collision_message(result)}")
        if result["status"] == "error":
            raise RuntimeError(result["detail"]["error"])


def verify_trajectory(arm, answer, start_deg, goal):
    if answer["timing"]["report"]["fraction_of_move"] != 1:
        raise ValueError("轨迹未覆盖完整路径")
    trajectory = answer["trajectory"]
    points = joint_targets(arm, trajectory, start_deg)
    final = arm.frames(trajectory["positions"][-1])[TOOL]
    distance = np.linalg.norm(final[:3, 3] - goal[:3, 3]) * 1000
    angle = math.degrees(Rotation.from_matrix(final[:3, :3].T @ goal[:3, :3]).magnitude())
    cfg = arm.config["planning"]
    if distance > cfg["goal_position_mm"] or angle > cfg["goal_rotation_deg"]:
        raise ValueError(f"终点超差 {distance:.3f} mm，{angle:.3f}°")
    return points, distance, angle


def run(arm, q, goal, world, directory, *, payload=None):
    """q 为弧度，goal 为 Base 下的抓取中心矩阵，平移单位为米。"""
    request = plan_request(arm, q, goal, world)
    (directory / "request.json").write_text(json.dumps(request, indent=2))
    # 每次规划使用当前标定，避免复用换相机前的碰撞模型。
    model = export(arm, directory, payload=payload)
    if arm.wrist is None:
        print("腕部相机待标定，本次碰撞检查不含相机")
    with closing(planner(directory, world["model"], model)) as client:
        print("正在加载 cuRobo，首次启动需要编译 GPU 内核", flush=True)
        check_fk(client, arm, q)
        print("正在规划路径并计算每个点的时间", flush=True)
        answer = client.plan(request)
        if answer["status"] != "planned":
            (directory / "failure.json").write_text(json.dumps(answer, ensure_ascii=False))
            raise RuntimeError(f"ORA 规划失败，{failure_message(answer)}。详见 {directory / 'failure.json'}")
        points, distance, angle = verify_trajectory(arm, answer, np.degrees(q), goal)
        trajectory = answer["trajectory"]
        print(f"正在复查 {len(points)} 个轨迹点的碰撞情况", flush=True)
        check_path(client, request, trajectory["positions"])

    times = np.arange(len(points)) * trajectory["dt_s"]
    np.savetxt(directory / "trajectory.csv", np.column_stack((times, points)), fmt="%.9f",
               delimiter=",", header="t_s,J1_deg,J2_deg,J3_deg,J4_deg,J5_deg,J6_deg", comments="")
    # 持物轨迹由放置、检查或交接技能下发。独立的空爪执行命令只读取 plan.json。
    filename = "carry.json" if payload else "plan.json"
    (directory / filename).write_text(json.dumps(answer, ensure_ascii=False, allow_nan=False))
    print(f"规划通过，共 {len(points)} 点，间隔 {trajectory['dt_s'] * 1000:g} ms，时长 {times[-1]:.3f} s")
    print(f"抓取中心终点误差 {distance:.3f} mm，{angle:.3f}°")
    print("终点关节角（°）", np.round(points[-1], 4))
    return answer


def add_target_args(parser, *, required):
    target = parser.add_mutually_exclusive_group(required=required)
    target.add_argument("--delta", nargs=3, type=float, metavar=("DX", "DY", "DZ"), help="Base 下平移 mm")
    target.add_argument("--goal", nargs=6, type=float, metavar=("X", "Y", "Z", "RX", "RY", "RZ"),
                        help="Base 下抓取中心的目标位姿（mm、°）")


def new_directory():
    # 4.2 生成的副本含 E05-Pro 注册表，子进程也会从这里加载 ORA。
    runtime = str(OUTPUT / "runtime")
    if runtime not in sys.path:
        sys.path.insert(0, runtime)
    directory = OUTPUT / "plans" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    directory.mkdir(parents=True)
    return directory


def plan(arm, *, scene=None, start_deg=None, goal=None, delta=None):
    """命令行和技能共用同一套场景、规划、逐点复查及保存流程。"""
    directory = new_directory()
    if scene is not None:
        from .motion_scene import load_scene
        q, world = load_scene(scene, arm, directory)
    else:
        q = np.deg2rad(start_deg)
        world = {"model": "none"}
        print("碰撞检查范围为机械臂自身及末端组件，未加载环境障碍物")
    start = arm.frames(q)[TOOL]
    goal = target_pose(start, goal, delta)
    print("起点关节角（°）", np.round(np.degrees(q), 4))
    print("抓取中心 XYZ（mm）", np.round(start[:3, 3] * 1000, 3), "→", np.round(goal[:3, 3] * 1000, 3))
    print("本次规划目录", directory, flush=True)
    return run(arm, q, goal, world, directory), directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--recorded", action="store_true", help="使用第一组历史实测关节角")
    source.add_argument("--start", nargs=6, type=float, metavar="°", help="起点 J1～J6")
    source.add_argument("--scene", type=Path, help="使用 Mac 同时采集的深度图和关节角")
    add_target_args(parser, required=True)
    args = parser.parse_args()
    start = readings()[0]["joints_deg"] if args.recorded else args.start
    plan(E05(), scene=args.scene, start_deg=start, goal=args.goal, delta=args.delta)


if __name__ == "__main__":
    main()
