"""Mac 采集 RGB-D 和机械臂状态。命令行保存空爪规划场景。"""

import argparse
from contextlib import closing
from pathlib import Path
import time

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


def intrinsics_matrix(intr):
    return np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]])


def rgbd(frames, align):
    """同一组图像保留两份深度。原生深度供 ORA 使用，对齐深度按 RGB 像素查距离。"""
    color, depth = frames.get_color_frame(), frames.get_depth_frame()
    cp = color.profile.as_video_stream_profile()
    dp = depth.profile.as_video_stream_profile()
    ci, di = cp.get_intrinsics(), dp.get_intrinsics()
    if any(di.coeffs):
        raise ValueError("请使用已校正的 RealSense 深度流")
    aligned = align.process(frames).get_depth_frame()
    scale = depth.get_units()
    data = {
        "rgb": np.array(color.get_data(), copy=True),
        "depth_m": np.asarray(depth.get_data(), dtype=np.float32) * scale,
        "aligned_depth_m": np.asarray(aligned.get_data(), dtype=np.float32) * scale,
        "K": intrinsics_matrix(di),
        "color_K": intrinsics_matrix(ci),
        "color_distortion_model": str(ci.model),
        "color_coeffs": np.asarray(ci.coeffs),
        "T_color_depth": color_from_depth(dp.get_extrinsics_to(cp)),
    }
    for stream, frame in (("color", color), ("depth", depth)):
        data[stream + "_frame_number"] = frame.get_frame_number()
        data[stream + "_timestamp_ms"] = frame.get_timestamp()
        data[stream + "_timestamp_domain"] = str(frame.get_frame_timestamp_domain())
    return data


class CameraPool:
    """首次请求某台相机时启动，后续复用同一条流。"""

    def __init__(self, calib):
        self.calib = calib
        self.streams = {}

    def serial(self, view):
        if view not in ("wrist", "global"):
            raise ValueError("相机应为 wrist 或 global")
        if view not in self.calib:
            camera = "腕部 D455" if view == "wrist" else "全局 D457"
            raise ValueError(f"请先标定{camera}，再采集图像")
        return self.calib[view]["serial"]

    def stream(self, view):
        serial = self.serial(view)
        if serial not in self.streams:
            import pyrealsense2 as rs

            config = rs.config()
            config.enable_device(serial)
            config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
            config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            pipeline = rs.pipeline()
            pipeline.start(config)
            self.streams[serial] = (pipeline, rs.align(rs.stream.color))
            for _ in range(10):
                pipeline.wait_for_frames(10000)

        return serial, *self.streams[serial]

    def close(self):
        for pipeline, _ in self.streams.values():
            pipeline.stop()
        self.streams.clear()


def capture_observation(robot, cameras, view):
    """返回可直接写入 NPZ 的图像和实测状态。时刻为 Mac 的 Unix 纳秒。"""
    serial, pipeline, align = cameras.stream(view)
    before = np.asarray(robot.request("ReadActPos", 0, show=False)[:6], dtype=float)
    pipeline.poll_for_frames()  # 丢掉机械臂停稳前积存的最后一帧
    frames = pipeline.wait_for_frames(10000)
    received = time.time_ns()
    pose = np.asarray(robot.request("ReadActPos", 0, show=False), dtype=float)
    pose_time = time.time_ns()
    if np.max(np.abs(pose[:6] - before)) > 0.05:
        raise ValueError("采集前后关节角有变化，请在静止时拍摄")
    state = Gripper(robot).read_state(show=False)
    gripper_time = time.time_ns()

    # 图像对齐放在状态读取之后，缩短采图与读位姿的间隔。
    image = rgbd(frames, align)
    image.update(serial=serial, host_time_ns=received)
    data = {view + "_" + k: v for k, v in image.items()}
    data.update(
        host_time_ns=received, pose_time_ns=pose_time, gripper_time_ns=gripper_time,
        joints_deg=pose[:6], tcp_pose=pose[6:12], tool=pose[12:18], ucs=pose[18:24],
        position=state.position, gripper_status=state.status, gripper_initialized=state.initialized,
    )
    return data


def load_scene(path, arm, directory):
    """保留原生深度内参。T_base_depth = T_base_color × T_color_depth。"""
    cameras = {}
    with np.load(path, allow_pickle=False) as data:
        q = np.radians(data["joints_deg"])
        frames = arm.frames(q)
        opening = arm.opening_mm(data["position"].item())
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
    return q, write_world(directory, cameras, q, opening)


def write_world(directory, cameras, q, opening_mm):
    """相机外参取拍照时的位姿，规划起点和夹爪开口取本次运动开始时的状态。"""
    from ora.environment.controllers import depth_world

    half = opening_mm / 2000
    source = depth_world.write_world_inputs(
        directory.resolve() / "world.npz", cameras=cameras, base_pose_world_xyzw=[0, 0, 0, 0, 0, 0, 1],
        joint_positions=q.tolist(), gripper_finger_qpos=[-half, half], gripper_directive=-1,
    )
    print("碰撞检查范围为机械臂自身及深度图可见区域，已加载", "、".join(cameras))
    return {"model": depth_world.WORLD_MODEL, "input": source}


def carry_view(obs, target_mm):
    """保留拍摄时的相机位姿，从原生深度中去掉已被抓起的器械表面。"""
    from scipy.spatial import cKDTree

    K = obs["K"]
    base = obs["T_base_color"] @ obs["T_color_depth"]
    depth = obs["depth_m"].copy()
    v, u = np.nonzero((depth > 0) & (depth < 2.5))
    if not len(v):
        raise ValueError("搬运场景没有有效深度")
    z = depth[v, u] * 1000
    rays = (np.column_stack((u, v)) - K[:2, 2]) / K.diagonal()[:2]
    xyz = np.column_stack((rays * z[:, None], z)) @ base[:3, :3].T + base[:3, 3] * 1000
    # 彩色图与原生深度的像素中心略有错位。只去掉和目标表面相距一个像素以内的点。
    pixel_mm = z / min(K[0, 0], K[1, 1])
    distance, _ = cKDTree(target_mm).query(xyz, distance_upper_bound=np.nextafter(pixel_mm.max(), np.inf))
    remove = distance <= pixel_mm
    depth[v[remove], u[remove]] = 0
    camera = {"depth_m": depth, "intrinsic_cv": K, "depth_range_m": [0, 2.5], "cam2world_cv": base}
    return camera, xyz[~remove]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", default="192.168.0.10")
    parser.add_argument("--cameras", nargs="+", choices=["wrist", "global"], default=["wrist"])
    parser.add_argument("--output", type=Path, default=ROOT / "data/ora/scene.npz")
    args = parser.parse_args()
    from ..calib.charuco import give_back_to_user, make_directory

    cameras = CameraPool(load_yaml(ROOT / "configs/calib.yaml"))
    try:
        for name in args.cameras:
            cameras.serial(name)
    except ValueError as exc:
        parser.error(str(exc))
    data = {}
    robot = RobotCommands(args.ip, 10003)
    with closing(robot.connection), closing(cameras):
        for name in args.cameras:
            obs = capture_observation(robot, cameras, name)
            if not obs["gripper_initialized"] or obs["gripper_status"] != 1:
                raise ValueError("本次规划使用已初始化、空载且静止的夹爪")
            if data and np.max(np.abs(obs["joints_deg"] - data["joints_deg"])) > 0.05:
                raise ValueError("切换相机时请保持机械臂静止")
            data.update(obs)
    make_directory(args.output.parent)
    np.savez_compressed(args.output, **data)
    give_back_to_user(args.output)
    print("已保存", args.output)


if __name__ == "__main__":
    main()
