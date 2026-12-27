"""Mac 常驻服务。采集 RGB-D 和状态，执行服务器下发的 ORA 轨迹。"""

import argparse
from contextlib import closing, suppress
from io import BytesIO
from itertools import islice
import json
import math
import os
import socket
import sys
import time

import numpy as np

from .e05 import E05, JOINTS
from .gripper import Gripper
from .motion_scene import CameraPool, capture_observation
from .send_commands import SPEED_OVERRIDE, RobotCommands, motion_time, trajectory_points

HOST = "127.0.0.1"
PORT = 11005
BATCH_SIZE = 500
BUFFER_SIZE = 5000
POLL_S = 0.025  # ReadServoEsJState 两次查询须相隔超过 20 ms
START_TOL_DEG = 0.001
JOINT_TOL_DEG = 0.05  # 项目要求每个关节与轨迹末点的最大偏差


def joint_targets(arm, trajectory, start_deg, *, start_tol=START_TOL_DEG):
    """将 ORA 的绝对关节角由弧度换成度，保留全部采样点。"""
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
    if not np.allclose(degrees[0], start_deg, atol=start_tol + 1e-9, rtol=0):
        raise ValueError("轨迹起点与当前关节角不符")
    # 包括起步和停下时的速度变化，防止终点被当作下一帧。
    velocity = np.diff(degrees, axis=0) / dt
    acceleration = np.diff(velocity, axis=0, prepend=np.zeros((1, 6)), append=np.zeros((1, 6))) / dt
    if np.abs(velocity).max() > plan["speed_deg_s"] + 1e-6:
        raise ValueError("轨迹超过项目关节速度")
    if np.abs(acceleration).max() > plan["acceleration_deg_s2"] + 1e-6:
        raise ValueError("轨迹超过项目关节加速度")
    return degrees.tolist()


def robot_state(robot):
    state = list(map(int, robot.request("ReadRobotState", 0, show=False)))
    if state[1] != 1 or state[2] or any(state[6:9]):
        raise RuntimeError(f"请查看示教器，当前控制箱状态 {state}")
    return state[0], state[12]  # 运动中、实际到位


def read_joints(robot):
    return np.array(robot.request("ReadActPos", 0, show=False)[:6], dtype=float)


class EmptyBatchError(TimeoutError):
    """整轮查询始终可写，索引和收点数始终为零。"""


def wait_buffer(command, sent):
    """等初始化清空旧点或本批点数更新。等待期间只读状态，不重发。"""
    always_empty = True
    for attempt in range(20):
        # 实机在 Init 返回 OK 后仍能读到上一段计数，首次查询留 50 ms。
        time.sleep(0.05 if sent == 0 and attempt == 0 else POLL_S)
        blocked, index, count = map(int, command("ReadServoEsJState"))
        if not 0 <= index <= count or (sent and count > sent):
            raise RuntimeError(f"控制箱点位索引 {index}，已收 {count} 点，Mac 已发 {sent} 点")
        if count == sent and (sent > 0 or blocked == 0):
            return blocked, index, count
        always_empty &= (blocked, index, count) == (0, 0, 0)
    stage = "等待收点" if sent else "清空缓冲区"
    error = EmptyBatchError if always_empty else TimeoutError
    raise error(f"{stage}超时，控制箱状态 {blocked}，索引 {index}，已收 {count} 点，Mac 已发 {sent} 点")


def idle_joints(robot):
    if robot_state(robot) != (0, 1) or int(robot.request("ReadCurFSM", 0, show=False)[0]) != 33:
        raise RuntimeError("首批未收到，机械臂未停稳待机，取消重装")
    return read_joints(robot)


def run_segment(robot, planned, dt, *, arm=None):
    """每次装载都从原规划生成衔接点，按实际执行的点数计时。"""
    def command(name, *fields):
        return robot.request(name, 0, *fields, show=False)

    points = connect_start(arm, read_joints(robot), planned) if arm is not None else planned
    goal = np.array(planned[-1])
    command("InitServoEsJ")
    sent = 0
    started = None
    reloaded = False
    try:
        while True:
            try:
                blocked, index, count = wait_buffer(command, sent)
            except EmptyBatchError:
                if reloaded or started is not None or sent > BATCH_SIZE:
                    raise
                points = connect_start(arm or E05(), idle_joints(robot), planned)
                print(f"首批收点为零，已按当前关节角重新衔接，共 {len(points)} 点", flush=True)
                command("InitServoEsJ")
                sent = 0
                reloaded = True
                continue
            if started is None and index:
                raise RuntimeError(f"伺服启动前控制箱点位索引已变为 {index}")
            if started is not None:
                if index == len(points):
                    drained = time.monotonic() - started
                    break
                robot_state(robot)
                if time.monotonic() - started > duration + 2:
                    raise TimeoutError(f"控制箱取点超时，进度 {index}/{len(points)}")
                if index == sent:
                    raise RuntimeError(f"第 {index} 点后控制箱缓冲区已空")

            size = min(BATCH_SIZE, len(points) - sent)
            if size and not blocked and count - index + size <= BUFFER_SIZE:
                # 每个点按整条轨迹编号，随后是 J1～J6 的绝对角度。
                batch = []
                for i in range(sent, sent + size):
                    batch.append(i)
                    batch.extend(f"{angle:.9f}" for angle in points[i])
                command("PushServoEsJ", size, *batch)
                sent += size
            elif started is None:
                if not sent:
                    raise RuntimeError("控制箱暂不接受 ServoEsJ 点位")
                if reloaded and not np.allclose(idle_joints(robot), points[0], atol=START_TOL_DEG + 1e-9, rtol=0):
                    raise RuntimeError("重装期间机械臂位置发生变化，未启动伺服")
                duration = (len(points) - 1) * dt
                started = time.monotonic()
                command("StartServoEsJ", dt, 0.05)

        # 记录连续满足末点误差的起始时间，避免把等待时间算成运动时间。
        reached = None
        while True:
            _, in_position = robot_state(robot)
            error = read_joints(robot) - goal
            elapsed = time.monotonic() - started
            if in_position and np.max(np.abs(error)) <= JOINT_TOL_DEG:
                if reached is None:
                    reached = elapsed
                if elapsed >= duration:
                    break
            else:
                reached = None
            if elapsed >= duration + 2:
                raise TimeoutError(f"未到达轨迹终点，启动后 {drained:.3f} s 缓冲区已空，已用 {elapsed:.3f} s，"
                                   f"实测减目标（°）{error.round(4)}")
            time.sleep(POLL_S)
    finally:
        if started is not None:
            command("GrpStop")

    deadline = time.monotonic() + 2
    # GrpStop 后等下一个状态周期，再确认已到位且回到 StandBy。
    time.sleep(POLL_S)
    while robot_state(robot) != (0, 1) or int(command("ReadCurFSM")[0]) != 33:
        if time.monotonic() >= deadline:
            raise TimeoutError("控制箱尚未回到待机状态")
        time.sleep(POLL_S)
    actual = read_joints(robot)
    if not np.allclose(actual, goal, atol=JOINT_TOL_DEG, rtol=0):
        raise RuntimeError(f"停稳后未到达轨迹终点，实测减目标（°）{(actual - goal).round(4)}")
    return {
        "count": len(points), "joints_deg": actual.tolist(), "drained_s": drained,
        "period_ms": dt * 1000, "elapsed_s": reached,
    }


def stream(robot, points, dt):
    """供单段轨迹执行器读取取空时间、到位时间和实测关节角。"""
    result = run_segment(robot, points, dt)
    return result["drained_s"], result["elapsed_s"], np.array(result["joints_deg"])


def send_json(file, message):
    data = json.dumps(message, allow_nan=False, separators=(",", ":"))
    file.write(data.encode() + b"\n")
    file.flush()


def receive_json(file):
    data = file.readline()
    if not data:
        raise EOFError("对方已断开")
    return json.loads(data)


def connect_start(arm, actual, points):
    """用五次曲线消除停稳偏差，随后按原样执行规划点。"""
    distance = float(np.max(np.abs(actual - points[0])))
    if distance < 1e-9:
        return points
    if distance > JOINT_TOL_DEG + START_TOL_DEG + 1e-9:
        raise ValueError(f"实测关节角偏离规划起点 {distance:.4f}°")
    plan = arm.config["planning"]
    duration = motion_time(distance, plan["speed_deg_s"], plan["acceleration_deg_s2"])
    duration = max(duration, (60 * distance / plan["jerk_deg_s3"]) ** (1 / 3))
    steps = math.ceil(duration / plan["period_s"])
    ramp = trajectory_points(actual, points[0], steps)
    return [p for p, _ in islice(ramp, steps + 1)] + points


def prepare_segments(robot, arm, job, names, *, start_tol=START_TOL_DEG):
    """先核对整组轨迹，执行各段时再按实测关节角平滑衔接。"""
    start = read_joints(robot)
    paths = {}
    for name in names:
        paths[name] = joint_targets(arm, job[name], start, start_tol=start_tol)
        start = paths[name][-1]
        start_tol = START_TOL_DEG

    # 整个动作只在开始前设置一次，段间保留现场调整的倍率。
    robot.request("SetOverride", 0, SPEED_OVERRIDE)

    def run(name):
        try:
            return run_segment(robot, paths[name], job[name]["dt_s"], arm=arm)
        except (ValueError, RuntimeError, OSError) as error:
            label = {"approach": "接近", "descent": "下降", "lift": "上提", "carry": "搬运", "retreat": "撤回"}
            raise RuntimeError(f"{label[name]}段，{error}") from error

    return run


def execute_grasp(robot, arm, gripper, job):
    """预张开、接近、下降、夹取，夹住才上提。"""
    run = prepare_segments(robot, arm, job, ("approach", "descent", "lift"))
    if gripper.move(**job["gripper"]).status != 1:
        raise RuntimeError("夹爪未能预张开到位")
    segments = {"approach": run("approach")}
    segments["descent"] = run("descent")
    state = gripper.move(0)
    if state.status == 2:
        segments["lift"] = run("lift")
        state = gripper.read_state(show=False)
        if not state.initialized or state.status not in (1, 2, 3):
            raise RuntimeError(f"上提后夹持状态未确定 {state}")
        status = "grasped" if state.status == 2 else "dropped"
    else:
        status = "empty" if state.status == 1 else "dropped"
    return status, segments, state


def release(gripper, held, command):
    """只张开夹爪，根据实际开口和夹持反馈判断是否松开。"""
    if command["position"] <= held.position:
        return "release_failed", held
    try:
        state = gripper.move(**command)
    except TimeoutError:
        return "release_failed", gripper.read_state(show=False)
    if state.status == 3:
        return "dropped", state
    if state.initialized and state.status == 1 and state.position > held.position:
        return "released", state
    return "release_failed", state


def execute_place(robot, arm, gripper, job):
    """搬运和下降后分别确认仍夹住器械，松开到位后撤回。"""
    carry = job["carry"] is not None
    names = ("carry", "descent") if carry else ("descent",)
    # 原位放回从上提后的实测角度衔接抓取时的下降轨迹。
    run = prepare_segments(robot, arm, job, (*names, "retreat"),
                           start_tol=START_TOL_DEG if carry else JOINT_TOL_DEG)
    segments = {}
    for name in names:
        segments[name] = run(name)
        state = gripper.read_state(show=False)
        if not state.initialized or state.status != 2:
            return "dropped", segments, state

    status, state = release(gripper, state, job["gripper"])
    if status != "released":
        return status, segments, state
    segments["retreat"] = run("retreat")
    state = gripper.read_state(show=False)
    status = "placed" if state.initialized and state.status == 1 else "release_failed"
    return status, segments, state


def confirm_receipt(object_id):
    """在运行 handover 的服务器终端确认接稳。"""
    if not sys.stdin.isatty():
        return False
    import termios

    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    try:
        return input(f"{object_id} 已到交接位。接稳后输入 y 并回车松爪，直接回车保持夹持：").strip().lower() == "y"
    except EOFError:
        return False


def execute_job(robot, arm, job, receiver_ready=None):
    """Mac 收完整段轨迹后核对起点，执行完再回报实测状态。"""
    op = job.get("op", "trajectory")
    gripper = Gripper(robot)
    state = gripper.read_state(show=False)

    def feedback(**result):
        if "joints_deg" not in result:
            result["joints_deg"] = read_joints(robot).tolist()
        return {**result, "gripper": state._asdict(), "opening_mm": arm.opening_mm(state.position)}

    if op == "state":
        return feedback()
    loaded = op in ("place", "carry", "handover")
    if loaded and state.initialized and state.status in (1, 3):
        if op == "handover":
            return feedback(status="dropped", receiver_ready=False)
        return feedback(status="dropped", segments={})
    if not state.initialized or state.status != (2 if loaded else 1):
        raise ValueError("需要夹住器械" if loaded else "需要已初始化、静止且空载的夹爪")
    if robot_state(robot)[0]:
        raise ValueError("机械臂仍在运动")

    if op == "trajectory":
        trajectory = job["trajectory"]
        points = joint_targets(arm, trajectory, read_joints(robot))
        robot.request("SetOverride", 0, SPEED_OVERRIDE)
        result = run_segment(robot, points, trajectory["dt_s"])
        if job.get("gripper") is not None:
            gripper.move(**job["gripper"])
        state = gripper.read_state(show=False)
        return feedback(**result)

    if op == "handover":
        target = np.asarray(job["joints_deg"], dtype=float)

        def at_target():
            return np.allclose(read_joints(robot), target, atol=JOINT_TOL_DEG + 1e-9, rtol=0)

        if target.shape != (6,) or not at_target():
            raise ValueError("关节角已偏离交接位")
        ready = receiver_ready is not None and receiver_ready(job["object_id"]) is True
        state = gripper.read_state(show=False)
        if state.initialized and state.status in (1, 3):
            status = "dropped"
        elif not state.initialized or state.status != 2 or robot_state(robot)[0] or not at_target():
            status = "release_failed"
        elif ready:
            status, state = release(gripper, state, job["gripper"])
        else:
            status = "waiting"
        return feedback(status=status, receiver_ready=ready)

    if op == "carry":
        if job["carry"] is None:
            return feedback(status="holding", segments={})
        run = prepare_segments(robot, arm, job, ("carry",))
        segments = {"carry": run("carry")}
        state = gripper.read_state(show=False)
        if not state.initialized or state.status not in (1, 2, 3):
            raise RuntimeError(f"搬运后夹持状态未确定 {state}")
        status = "holding" if state.status == 2 else "dropped"
    else:
        execute = execute_grasp if op == "grasp" else execute_place
        status, segments, state = execute(robot, arm, gripper, job)
    final = next(reversed(segments.values()))
    return feedback(status=status, segments=segments, joints_deg=final["joints_deg"])


def select_bbox(rgb):
    """在 Mac 的当前彩色帧上拖框，返回左上角和右下角（不含）的像素坐标。"""
    import cv2

    window = "DragonClaw - Select instrument or placement area"
    print("拖框选择器械或放置区域，回车或空格确定，按 C 取消", flush=True)
    try:
        image = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        x, y, w, h = cv2.selectROI(window, image, fromCenter=False, printNotice=False)
    except cv2.error as exc:
        raise RuntimeError(f"Mac 画框失败，{exc}") from exc
    finally:
        with suppress(cv2.error):
            cv2.destroyWindow(window)
            cv2.waitKey(1)
    if not w or not h:
        raise ValueError("已取消画框")
    return [x, y, x + w, y + h]


def serve_once(listener, robot: RobotCommands, cameras=None, arm=None, receiver_ready=None):
    """一次请求一个连接。图像以无损 NPZ 紧跟在 JSON 长度字段后。"""
    conn, _ = listener.accept()
    with suppress(ConnectionError), conn, conn.makefile("rwb") as file:
        def ask_server(object_id):
            send_json(file, {"confirm_receipt": object_id})
            return receive_json(file)["receiver_ready"]

        try:
            job = receive_json(file)
            op = job.get("op", "trajectory")
            if op == "observe":
                view = job["view"]
                data = capture_observation(robot, cameras, view)
                if job.get("select_bbox"):
                    data["bbox"] = select_bbox(data[view + "_rgb"])
                packet = BytesIO()
                np.savez_compressed(packet, **data)
            elif op in ("state", "trajectory", "grasp", "place", "carry", "handover"):
                result = execute_job(robot, arm or E05(), job, receiver_ready or ask_server)
            else:
                raise ValueError(f"未知操作 {op}")
        except (KeyError, ValueError, TypeError, RuntimeError, OSError, EOFError, ImportError) as exc:
            send_json(file, {"error": str(exc)})
            return
        if op == "observe":
            send_json(file, {"bytes": packet.tell()})
            file.write(packet.getbuffer())
            print(f"已采集 {view}，彩色帧 {data[view + '_color_frame_number']}", flush=True)
        else:
            send_json(file, result)


def request(job, port=None):
    """服务器走当前 SSH 会话的套接字。Mac 本机也可传入端口直接调用。"""
    address = os.getenv("DRAGONCLAW_SOCKET") if port is None else (HOST, port)
    if not address:
        raise RuntimeError("请在 Mac 用 bash tools/ora/connect.sh 登录服务器")
    with socket.socket(socket.AF_UNIX if port is None else socket.AF_INET) as conn:
        conn.connect(address)
        with conn.makefile("rwb") as file:
            send_json(file, job)
            reply = receive_json(file)
            if job.get("op") == "handover" and reply.get("confirm_receipt") == job["object_id"]:
                send_json(file, {"receiver_ready": confirm_receipt(job["object_id"])})
                reply = receive_json(file)
            if "error" in reply:
                raise ValueError(reply["error"])
            if "bytes" in reply:
                return file.read(reply["bytes"])
            return reply


def state(port=None):
    """只读当前关节角、夹持状态和开口，无需拍照。"""
    return request({"op": "state"}, port)


def submit(port=None, plan=None, gripper=None):
    """服务器一次发送 ORA 返回的整段轨迹。"""
    if not plan or plan["status"] != "planned":
        raise ValueError("需要 ORA 规划成功的轨迹")
    return request({"op": "trajectory", "trajectory": plan["trajectory"], "gripper": gripper}, port)


def submit_grasp(approach, descent, lift, gripper, port=None):
    """一次下发预抓取、下降、上提轨迹和夹爪参数。"""
    if not approach or approach["status"] != "planned":
        raise ValueError("需要 ORA 规划成功的预抓取轨迹")
    return request({
        "op": "grasp", "approach": approach["trajectory"], "descent": descent,
        "lift": lift, "gripper": gripper,
    }, port)


def carry_trajectory(plan):
    if plan is None:
        return None
    if plan["status"] != "planned":
        raise ValueError("需要 ORA 规划成功的搬运轨迹")
    return plan["trajectory"]


def submit_place(carry, descent, retreat, gripper, port=None):
    """一次下发搬运、下降、释放和撤回。原位放回时 carry 为 None。"""
    return request({
        "op": "place", "carry": carry_trajectory(carry),
        "descent": descent, "retreat": retreat, "gripper": gripper,
    }, port)


def submit_carry(plan, port=None):
    """持物到位后保持夹持。已在目标位时传 None。"""
    return request({"op": "carry", "carry": carry_trajectory(plan)}, port)


def submit_handover(object_id, joints_deg, gripper, port=None):
    """Mac 收到接稳信号后松爪，机械臂保持原位。"""
    return request({"op": "handover", "object_id": object_id, "joints_deg": np.asarray(joints_deg).tolist(),
                    "gripper": gripper}, port)


def main(receiver_ready=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", default="192.168.0.10", help="E05-Pro 控制箱 IP")
    args = parser.parse_args()
    arm = E05()
    robot = RobotCommands(args.ip, 10003)
    with closing(robot.connection), closing(CameraPool(arm.calib)) as cameras, \
            socket.create_server((HOST, PORT)) as listener:
        print(f"已连接 {args.ip}:10003，等待服务器请求，按 Ctrl+C 退出", flush=True)
        try:
            while True:
                serve_once(listener, robot, cameras, arm, receiver_ready)
        except KeyboardInterrupt:
            print()


if __name__ == "__main__":
    main()
