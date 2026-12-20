"""整段轨迹接口。服务器提交 ORA 规划结果，Mac 通过已有的控制箱连接逐点发送。"""

import json
import socket
import time

import numpy as np

from .e05 import E05, JOINTS
from .gripper import Gripper
from .send_commands import RobotCommands

HOST = "127.0.0.1"
PORT = 11005


def joint_targets(arm, trajectory, start_deg):
    """ORA 的行是绝对关节角（rad）。Mac 只换单位和定时，不再插值。"""
    dt = trajectory["dt_s"]
    plan = arm.config["planning"]
    if trajectory["joint_names"] != JOINTS or dt != plan["period_s"]:
        raise ValueError("应按 J1～J6 排列，并在服务器采样到配置周期")
    q = np.asarray(trajectory["positions"], dtype=float)
    if q.ndim != 2 or q.shape[1] != 6 or len(q) < 2 or not np.isfinite(q).all():
        raise ValueError("轨迹应包含至少两行，每行六个有限关节角")
    if np.any((q < arm.lower) | (q > arm.upper)):
        raise ValueError("关节角超出机型范围")
    degrees = np.rad2deg(q)
    if not np.allclose(degrees[0], start_deg, atol=0.001, rtol=0):
        raise ValueError("轨迹起点与当前关节角不符")
    # 包括起步和停下时的速度变化，防止终点被当作下一帧。
    velocity = np.diff(degrees, axis=0) / dt
    acceleration = np.diff(velocity, axis=0, prepend=np.zeros((1, 6)), append=np.zeros((1, 6))) / dt
    if np.abs(velocity).max() > plan["speed_deg_s"] + 1e-6:
        raise ValueError("轨迹超过项目关节速度")
    if np.abs(acceleration).max() > plan["acceleration_deg_s2"] + 1e-6:
        raise ValueError("轨迹超过项目关节加速度")
    return degrees.tolist()


def wait_until(deadline):
    """先休眠，最后 1 ms 用高精度时钟等到发送时刻。"""
    delay = deadline - time.perf_counter()
    if delay > 0.001:
        time.sleep(delay - 0.001)
    while (now := time.perf_counter()) < deadline:
        pass
    return now


def stream(robot, points, dt):
    """逐点调用控制箱接口，并返回相邻两次调用的实测间隔。"""
    times = []
    robot.request("StartServo", 0, dt, 0.05, show=False)
    try:
        deadline = time.perf_counter()
        for point in points:
            now = wait_until(deadline)
            times.append(now)
            robot.request("PushServoJ", 0, *point, show=False)
            # 从实际发送时刻算下一个周期，迟到时不挤压后续点的间隔。
            deadline = now + dt
        time.sleep(max(0, deadline - time.perf_counter()))
    finally:
        robot.request("GrpStop", 0, show=False)
    return np.diff(times) * 1000


def send_json(file, message):
    data = json.dumps(message, allow_nan=False, separators=(",", ":"))
    file.write(data.encode() + b"\n")
    file.flush()


def receive_json(file):
    data = file.readline()
    if not data:
        raise EOFError("对方已断开")
    return json.loads(data)


def serve_once(listener, robot: RobotCommands):
    """Mac 收完整段轨迹后读取关节角核对起点，执行完再回报结果。"""
    arm = E05()

    def joints():
        return list(map(float, robot.request("ReadActPos", 0, show=False)[:6]))

    conn, _ = listener.accept()
    with conn, conn.makefile("rwb") as file:
        try:
            job = receive_json(file)
            trajectory = job["trajectory"]
            points = joint_targets(arm, trajectory, joints())
            intervals = stream(robot, points, trajectory["dt_s"])
            gripper = Gripper(robot)
            if job.get("gripper") is not None:
                gripper.move(**job["gripper"])
            state = gripper.read_state(show=False)
            send_json(file, {
                "count": len(points), "joints_deg": joints(),
                "interval_ms": {"mean": intervals.mean(), "min": intervals.min(), "max": intervals.max()},
                "gripper": state._asdict(), "opening_mm": arm.opening_mm(state.position),
            })
        except (KeyError, ValueError, TypeError, RuntimeError, TimeoutError) as exc:
            send_json(file, {"error": str(exc)})


def submit(port, plan, gripper=None):
    """服务器经 SSH 转发的本地端口，一次发送 ORA 返回的整段轨迹。"""
    if not plan or plan["status"] != "planned":
        raise ValueError("需要 ORA 规划成功的轨迹")
    trajectory = plan["trajectory"]
    with socket.create_connection((HOST, port)) as conn, conn.makefile("rwb") as file:
        send_json(file, {"trajectory": trajectory, "gripper": gripper})
        reply = receive_json(file)
        if "error" in reply:
            raise ValueError(reply["error"])
        return reply
