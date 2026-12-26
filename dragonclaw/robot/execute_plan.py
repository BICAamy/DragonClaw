"""Mac 读取指定的 ORA 轨迹，核对起点后直接执行一次空爪运动。"""

import argparse
from contextlib import closing
import json
from pathlib import Path
import re
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

from .bridge import read_joints, robot_state, stream
from .e05 import E05
from .gripper import Gripper
from .ora_model import OUTPUT, ROBOT, TOOL
from .ora_plan import verify_trajectory
from .send_commands import SPEED_OVERRIDE, RobotCommands


def download(run):
    name = Path(run).name
    if not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[0-9]{6}", name):
        raise ValueError("请传入服务器打印的本次规划目录或末尾的时间戳")
    local = OUTPUT / "plans" / name / "plan.json"
    if local.exists():
        return json.loads(local.read_text())
    path = f"/home/ubuntu/LSL/DragonClaw/data/ora/e05_pro/plans/{name}/plan.json"
    return json.loads(subprocess.check_output(["ssh", "5090", "cat", path]))


def prepare(arm, plan):
    request = plan["request"]
    if plan["status"] != "planned" or request["robot"] != ROBOT or request["world"]["model"] == "none":
        raise ValueError("请选择带深度场景且规划通过的 E05-Pro 轨迹")
    if request["goal"]["tool_frame"] != TOOL or request["held_object"]["source"] != "none":
        raise ValueError("本次只执行空爪 GraspTCP 轨迹")
    q = request["start"]["joint_positions"]
    xyz_quat = request["goal"]["pose_base_xyzw"]
    goal = np.eye(4)
    goal[:3, 3] = xyz_quat[:3]
    goal[:3, :3] = Rotation.from_quat(xyz_quat[3:]).as_matrix()
    points, _, _ = verify_trajectory(arm, plan, np.degrees(q), goal)
    dt = plan["trajectory"]["dt_s"]
    delta = (goal[:3, 3] - arm.frames(q)[TOOL][:3, 3]) * 1000
    print(f"计划位移 Base（mm）{delta.round(2)}，共 {len(points)} 点，预计 {(len(points) - 1) * dt:.3f} s")
    print("目标关节角（°）", np.round(points[-1], 3), flush=True)
    return points, dt


def execute(robot, points, dt):
    claw = Gripper(robot).read_state(show=False)
    if not claw.initialized or claw.status != 1:
        raise ValueError("需要已初始化、静止且空载的夹爪")
    if robot_state(robot)[0] or not np.allclose(read_joints(robot), points[0], atol=0.001, rtol=0):
        raise ValueError("机械臂未静止在轨迹起点，请重新采集场景并规划")
    robot.request("SetOverride", 0, SPEED_OVERRIDE)
    drained, reached, actual = stream(robot, points, dt)
    arm = E05()
    start, end = (arm.frames(np.radians(q))[TOOL] for q in (points[0], actual))
    delta = (end[:3, 3] - start[:3, 3]) * 1000
    print(f"伺服启动后 {drained:.3f} s 缓冲区已空，{reached:.3f} s 关节进入终点误差范围")
    print(f"实测位移 Base（mm）{delta.round(2)}，直线位移 {np.linalg.norm(delta):.2f} mm")
    print("实测减目标（°）", (actual - points[-1]).round(4))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", help="服务器打印的本次规划目录或时间戳")
    parser.add_argument("--ip", default="192.168.0.10")
    args = parser.parse_args()
    points, dt = prepare(E05(), download(args.run))
    robot = RobotCommands(args.ip, 10003)
    with closing(robot.connection):
        execute(robot, points, dt)


if __name__ == "__main__":
    main()
