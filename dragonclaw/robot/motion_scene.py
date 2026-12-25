"""Mac 在机械臂静止、夹爪空载时采集规划场景。服务器用同一帧的关节角定位相机。"""

import argparse
from contextlib import closing
from pathlib import Path

import numpy as np

from .e05 import ROOT, load_yaml
from .gripper import Gripper
from .send_commands import RobotCommands


def color_from_depth(extrinsics):
    """RealSense 按列保存旋转，平移单位为米。"""
    matrix = np.eye(4)
    matrix[:3, :3] = np.asarray(extrinsics.rotation).reshape(3, 3, order="F")
    matrix[:3, 3] = extrinsics.translation
    return matrix


def capture(serial):
    import pyrealsense2 as rs

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    profile = pipeline.start(config)
    try:
        depth = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        color = next(p for sensor in profile.get_device().query_sensors()
                     for p in sensor.get_stream_profiles() if p.stream_type() == rs.stream.color)
        intr = depth.get_intrinsics()
        if any(intr.coeffs):
            raise ValueError("请使用已校正的 RealSense 深度流")
        for _ in range(10):
            frame = pipeline.wait_for_frames(10000).get_depth_frame()
        return {
            "serial": serial,
            "depth_m": np.asanyarray(frame.get_data()).astype(np.float32) * frame.get_units(),
            "K": [[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]],
            "T_color_depth": color_from_depth(depth.get_extrinsics_to(color)),
        }
    finally:
        pipeline.stop()


def load_scene(path, arm, directory):
    """保留原生深度内参。T_base_depth = T_base_color × T_color_depth。"""
    from ora.environment.controllers import depth_world

    cameras = {}
    with np.load(path, allow_pickle=False) as data:
        q = np.radians(data["joints_deg"])
        frames = arm.frames(q)
        half = arm.opening_mm(data["position"].item()) / 2000
        for name, camera in (("wrist", "wrist"), ("global", "agentview")):
            if name + "_depth_m" not in data:
                continue
            if name + "_color" not in frames or data[name + "_serial"].item() != arm.calib[name]["serial"]:
                raise ValueError(f"{name} 相机与标定不匹配")
            depth = data[name + "_depth_m"]
            if not np.any((depth > 0) & (depth < 2.5)):
                raise ValueError(f"{name} 没有有效深度")
            cameras[camera] = {
                "depth_m": depth, "intrinsic_cv": data[name + "_K"], "depth_range_m": [0, 2.5],
                "cam2world_cv": frames[name + "_color"] @ data[name + "_T_color_depth"],
            }
    source = depth_world.write_world_inputs(
        directory.resolve() / "world.npz", cameras=cameras, base_pose_world_xyzw=[0, 0, 0, 0, 0, 0, 1],
        joint_positions=q.tolist(), gripper_finger_qpos=[-half, half], gripper_directive=-1,
    )
    print("碰撞检查范围为机械臂自身及深度图可见区域，已加载", "、".join(cameras))
    return q, {"model": depth_world.WORLD_MODEL, "input": source}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", default="192.168.0.10")
    parser.add_argument("--cameras", nargs="+", choices=["wrist", "global"], default=["wrist"])
    parser.add_argument("--output", type=Path, default=ROOT / "data/ora/scene.npz")
    args = parser.parse_args()
    from ..calib.charuco import give_back_to_user, make_directory

    calib = load_yaml(ROOT / "configs/calib.yaml")
    for name in args.cameras:
        if name not in calib:
            camera = "腕部 D455" if name == "wrist" else "全局 D457"
            parser.error(f"请先标定{camera}，再采集深度图")
    data = {}
    robot = RobotCommands(args.ip, 10003)
    with closing(robot.connection):
        before = robot.read_pose()[:6]
        state = Gripper(robot).read_state()
        if not state.initialized or state.status != 1:
            raise ValueError("本次规划使用已初始化、空载且静止的夹爪")
        for name in args.cameras:
            frame = capture(calib[name]["serial"])
            data.update({name + "_" + key: value for key, value in frame.items()})
        joints = robot.read_pose()[:6]
    if np.max(np.abs(np.subtract(joints, before))) > 0.05:
        raise ValueError("采集前后关节角有变化，请在静止时拍摄")
    make_directory(args.output.parent)
    np.savez_compressed(args.output, joints_deg=joints, position=state.position, **data)
    give_back_to_user(args.output)
    print("已保存", args.output)


if __name__ == "__main__":
    main()
