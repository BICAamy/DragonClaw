"""获取当前视角，或用 ORA 移动到指定腕部观察位后重新拍摄。"""

from io import BytesIO
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from ..robot import bridge, ora_plan
from ..robot.e05 import E05, ROOT

OBSERVATIONS = ROOT / "data/observations"


def unpack(source, view):
    with np.load(source, allow_pickle=False) as scene:
        return {k.removeprefix(view + "_"): v.item() if v.ndim == 0 else v
                for k, v in scene.items()}


def load_observation(path):
    """按拍摄时的外参还原一次观察，路径可指向目录或 scene.npz。"""
    path = Path(path)
    scene = path / "scene.npz" if path.is_dir() else path
    state = json.loads(scene.with_name("state.json").read_text())
    obs = unpack(scene, state["view"])
    for key in ("T_base_color", "T_base_grasp", "grasp_pose"):
        state[key] = np.asarray(state[key])
    return {**state, **obs, "scene": scene}


def snapshot(arm, view, *, select_bbox=False, **motion):
    packet = bridge.request({"op": "observe", "view": view, "select_bbox": select_bbox})
    obs = unpack(BytesIO(packet), view)
    if obs["serial"] != arm.calib[view]["serial"]:
        raise ValueError(f"{view} 相机序列号与服务器标定不一致")
    frames = arm.frames(np.radians(obs["joints_deg"]))
    grasp = frames["grasp_tcp"]
    angles = Rotation.from_matrix(grasp[:3, :3]).as_euler("xyz", degrees=True)
    obs.update(view=view, T_base_color=frames[view + "_color"], T_base_grasp=grasp,
               grasp_pose=np.r_[grasp[:3, 3] * 1000, angles],
               opening_mm=arm.opening_mm(obs["position"]), **motion)

    directory = OBSERVATIONS / f"{view}_{obs['host_time_ns']}"
    directory.mkdir(parents=True)
    # 原始包可直接传给 ora_plan --scene。单独导出的深度 PNG 与 RGB 像素一一对应。
    obs["scene"] = directory / "scene.npz"
    obs["scene"].write_bytes(packet)
    Image.fromarray(obs["rgb"]).save(directory / "rgb.png")
    depth_mm = np.rint(obs["aligned_depth_m"] * 1000).astype(np.uint16)
    Image.fromarray(depth_mm).save(directory / "depth_mm.png")
    meta = {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in obs.items()
            if k not in ("rgb", "depth_m", "aligned_depth_m", "scene")}
    (directory / "state.json").write_text(json.dumps(meta, indent=2, allow_nan=False))
    return obs


def observe(view="wrist", *, goal=None, delta=None, select_bbox=False):
    """默认原位拍摄。goal 为 Base 下的 GraspTCP 位姿（mm、°），delta 为 Base 平移量（mm）。"""
    arm = E05()
    if view not in ("wrist", "global"):
        raise ValueError("相机应为 wrist 或 global")
    if view not in arm.calib:
        raise ValueError(f"{view} 相机待标定，请同步 configs/calib.yaml")
    if goal is None and delta is None:
        return snapshot(arm, view, select_bbox=select_bbox)
    if view != "wrist" or (goal is not None and delta is not None):
        raise ValueError("只有腕部相机可移动，请指定 goal 或 delta 其中一项")

    before = snapshot(arm, view)
    if not before["gripper_initialized"] or before["gripper_status"] != 1:
        raise ValueError("观察位运动需要已初始化、静止且空载的夹爪")
    plan, directory = ora_plan.plan(arm, scene=before["scene"], goal=goal, delta=delta)
    result = bridge.submit(plan=plan)
    print(f"已执行 {result['count']} 点，实测到位 {result['elapsed_s']:.3f} s，重新拍摄", flush=True)
    return snapshot(arm, view, select_bbox=select_bbox, plan_id=directory.name,
                    before=before["scene"].parent.name, execution=result)
