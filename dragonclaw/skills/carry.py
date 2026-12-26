"""放置、检查和交接共用的持物记录与搬运规划。"""

import json
from pathlib import Path

import numpy as np

from .observe import load_observation
from ..robot import bridge, ora_plan
from ..robot.motion_scene import carry_view, write_world
from ..robot.ora_model import HELD, OUTPUT
from ..robot.payload import check_payload, payload_spheres


def read_record(plan_id, name):
    path = OUTPUT / "plans" / Path(plan_id).name / f"{name}.json"
    return json.loads(path.read_text())


def load_grasp(grasp_id=None, *, plan_only=False):
    current = grasp_id is None
    if grasp_id is not None and not plan_only:
        raise ValueError("指定历史抓取记录时请加 --plan-only")
    if grasp_id is None:
        if not HELD.exists():
            raise ValueError("当前没有夹持记录，请先执行 grasp")
        grasp_id = HELD.read_text().strip()
    record = read_record(grasp_id, "grasp")
    if record["status"] != "grasped" and not (plan_only and record["status"] == "planned"):
        raise ValueError("这次抓取没有夹住器械")
    directory = OUTPUT / "plans" / Path(grasp_id).name
    # 指定抓取编号时从上提末点开始，当前器械的预览则接续最近一次实测位置。
    latest = directory / "holding.json"
    if current and latest.exists():
        record.update(json.loads(latest.read_text()))
    with np.load(directory / "contact.npz") as data:
        return record, dict(data)


def holding_state(record, contact, plan_only):
    if plan_only:
        return {"joints_deg": record.get("joints_deg", np.degrees(contact["descent_rad"][0]).tolist()),
                "opening_mm": record.get("opening_mm", record["width_mm"])}
    state = bridge.state()
    grip = state["gripper"]
    if grip["initialized"] and grip["status"] in (1, 3):
        return dict(state, status="dropped", segments={})
    if not grip["initialized"] or grip["status"] != 2:
        raise ValueError("夹爪当前没有夹住器械")
    return state


def save_result(path, result):
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    if result["status"] == "planned" or not HELD.exists() or HELD.read_text().strip() != result["grasp_id"]:
        return result
    if result["status"] in ("placed", "released", "dropped"):
        HELD.unlink()
    elif result["gripper"]["status"] == 2:
        latest = OUTPUT / "plans" / result["grasp_id"] / "holding.json"
        state = json.loads(latest.read_text()) if latest.exists() else {}
        state.update(joints_deg=result["joints_deg"], opening_mm=result["opening_mm"])
        if "source_scene" in result:
            state["source_scene"] = result["source_scene"]
        if result.get("verification") in ("matched", "mismatch"):
            state["verification"] = result["verification"]
        latest.write_text(json.dumps(state, allow_nan=False))
    return result


def base_points(tcp, points):
    return points @ tcp[:3, :3].T + tcp[:3, 3] * 1000


def carry_scene(record, contact, destination, start=None):
    """优先使用起点与目的地的视野。静态图去掉桌上目标，检查图去掉手中目标。"""
    source = (start or record).get("source_scene", record["scene"])
    target = destination["scene"] if destination else record["scene"]
    measured = contact.get("measured_tcp_mm", contact["target_tcp_mm"])
    cameras, clouds, poses = {}, [], []
    for path in dict.fromkeys((source, target, record["scene"])):
        obs = load_observation(path)
        if any(np.allclose(obs["T_base_color"], pose, atol=1e-5) for pose in poses):
            continue
        if not np.any((obs["depth_m"] > 0) & (obs["depth_m"] < 2.5)):
            continue
        tcp = obs["T_base_grasp"] if obs["gripper_status"] == 2 else np.asarray(record["T_base_contact"])
        camera, cloud = carry_view(obs, base_points(tcp, measured))
        name = "wrist" if obs["view"] == "wrist" else "agentview"
        if name in cameras:
            name = "agentview" if name == "wrist" else "wrist"
        cameras[name] = camera
        clouds.append(cloud)
        poses.append(obs["T_base_color"])
        if len(cameras) == 2:
            break
    if not cameras:
        raise ValueError("搬运场景没有有效深度")
    return cameras, np.vstack(clouds)


def plan_carry(arm, q, goal, opening, directory, contact, cameras, others):
    spheres = payload_spheres(contact["target_tcp_mm"], contact["bottom_tcp_mm"])
    world = write_world(directory, cameras, q, opening)
    print(f"带物搬运，器械用 {len(spheres)} 个碰撞球表示", flush=True)
    plan = ora_plan.run(arm, q, goal, world, directory, payload=spheres)
    check_payload(arm, plan["trajectory"]["positions"], spheres, others)
    return plan
