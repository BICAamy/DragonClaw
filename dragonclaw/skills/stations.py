"""空爪示教两个工位。抓取后按实测起点搬运，到位后复核或交接。"""

import json

import numpy as np
from scipy.spatial.transform import Rotation

from .carry import carry_scene, holding_state, load_grasp, plan_carry, read_record, save_result
from .observe import observe
from .recognition import CLASSES, review
from ..robot import bridge, ora_plan
from ..robot.e05 import E05
from ..robot.ora_model import OUTPUT

STATIONS = OUTPUT / "stations.json"
NAMES = {"inspect": "检查位", "handover": "交接位"}


def stations():
    return json.loads(STATIONS.read_text()) if STATIONS.exists() else {}


def teach(name):
    """记录示教器摆好的 GraspTCP 位姿与视野内的静态环境，机械臂不动。"""
    if name not in NAMES:
        raise ValueError("可示教 inspect 或 handover")
    obs = observe("wrist")
    if not obs["gripper_initialized"] or obs["gripper_status"] != 1:
        raise ValueError("请在夹爪初始化、空载时示教")
    poses = stations()
    poses[name] = {"T_base_grasp": obs["T_base_grasp"].tolist(), "grasp_pose": obs["grasp_pose"].tolist(),
                   "joints_deg": obs["joints_deg"].tolist(), "scene": str(obs["scene"])}
    STATIONS.parent.mkdir(parents=True, exist_ok=True)
    STATIONS.write_text(json.dumps(poses, indent=2, allow_nan=False))
    return poses[name]


def at_station(arm, q, goal):
    actual = arm.frames(q)["grasp_tcp"]
    cfg = arm.config["planning"]
    mm = np.linalg.norm(actual[:3, 3] - goal[:3, 3]) * 1000
    angle = np.degrees(Rotation.from_matrix(actual[:3, :3].T @ goal[:3, :3]).magnitude())
    return mm <= cfg["goal_position_mm"] and angle <= cfg["goal_rotation_deg"]


def arrive(name, record, contact, plan_only, start=None):
    station = stations().get(name)
    if station is None:
        raise ValueError(f"请先用 teach {name} 记录{NAMES[name]}")
    goal = np.asarray(station["T_base_grasp"])
    state = start if start is not None else holding_state(record, contact, plan_only)
    directory = ora_plan.new_directory()
    path = directory / f"{name}.json"
    result = {"plan_id": directory.name, "grasp_id": record["plan_id"], "object_id": record["object_id"],
              "start_deg": state["joints_deg"], "T_base_goal": station["T_base_grasp"]}
    if state.get("status") == "dropped":
        return path, save_result(path, {**result, **state})

    arm = E05()
    q = np.radians(state["joints_deg"])
    plan = None
    if not at_station(arm, q, goal):
        cameras, others = carry_scene(record, contact, station, start)
        plan = plan_carry(arm, q, goal, state["opening_mm"], directory, contact, cameras, others)
    result.update(carry=plan is not None, source_scene=station["scene"])
    if plan_only:
        end = np.degrees(plan["trajectory"]["positions"][-1]).tolist() if plan else state["joints_deg"]
        result.update(status="planned", joints_deg=end, opening_mm=state["opening_mm"])
    else:
        result.update(bridge.submit_carry(plan))
        if result["status"] == "holding" and not at_station(arm, np.radians(result["joints_deg"]), goal):
            raise ValueError(f"实测抓取中心未到{NAMES[name]}")
    return path, save_result(path, result)


def inspect(view="wrist", *, recognizer=None, expected_class_id=None, plan_only=False, grasp_id=None):
    """到检查位拍新图。识别器接收 RGB、相机序列号和拍摄时间戳。"""
    if view not in ("wrist", "global") or view not in E05().calib:
        raise ValueError(f"{view} 相机待标定，请同步 configs/calib.yaml")
    record, contact = load_grasp(grasp_id, plan_only=plan_only)
    expected = record["class_id"] if expected_class_id is None else str(expected_class_id).zfill(2)
    if expected is not None and expected not in CLASSES:
        raise ValueError("器械类别应使用 D1 编号 01～16")
    path, result = arrive("inspect", record, contact, plan_only)
    if result["status"] != "holding":
        return result

    obs = observe(view)
    grip = {"initialized": obs["gripper_initialized"], "status": obs["gripper_status"], "position": obs["position"]}
    result.update(scene=str(obs["scene"]), source_scene=str(obs["scene"]), view=view, host_time_ns=obs["host_time_ns"],
                  gripper=grip, opening_mm=obs["opening_mm"], joints_deg=obs["joints_deg"].tolist())
    if not grip["initialized"] or grip["status"] not in (1, 2, 3):
        raise ValueError("拍照时夹持状态未确定")
    if grip["status"] != 2:
        return save_result(path, dict(result, status="dropped"))
    result.update(review(obs, contact["target_tcp_mm"], record["object_id"], expected, recognizer))
    return save_result(path, dict(result, status="inspected"))


def handover(*, plan_only=False, grasp_id=None, from_inspect=None):
    """到交接位保持夹持，等待 Mac 的接稳信号。from_inspect 仅用于串联两次预览。"""
    start = None
    if from_inspect is not None:
        if not plan_only or grasp_id is not None:
            raise ValueError("--from-inspect 仅与 --plan-only 一起使用，无需 --grasp-id")
        start = read_record(from_inspect, "inspect")
        if start["status"] not in ("planned", "inspected"):
            raise ValueError("检查记录中没有可用的持物终点")
        grasp_id = start["grasp_id"]
    record, contact = load_grasp(grasp_id, plan_only=plan_only)
    if not plan_only and record.get("verification") == "mismatch":
        raise ValueError("复核类别不符，仍保持夹持。可重新检查或用 place origin 放回")
    path, result = arrive("handover", record, contact, plan_only, start)
    if result["status"] != "holding":
        return result

    print("已到交接位，请在 Mac 的 bridge 终端确认接稳", flush=True)
    command = {"position": 1000, "speed": record["command"]["speed"]}
    result.update(bridge.submit_handover(record["object_id"], result["joints_deg"], command))
    return save_result(path, dict(result, command=command))
