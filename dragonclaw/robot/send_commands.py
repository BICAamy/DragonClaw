"""通过 10003 测试 E05-Pro 命令，打印发送报文和控制箱回复。"""

import argparse
import math
import socket
import threading
import time


TCP_SPEED = 30.0           # 空间连续点动的平移速度上限，mm/s
TCP_ACCELERATION = 20.0    # mm/s²
ANGULAR_SPEED = 10.0       # 空间点动的姿态角速度上限，°/s
ANGULAR_ACCELERATION = 10.0  # 姿态角各分量，°/s²
JOINT_SPEED = 10.0         # 关节点动速度，°/s
JOINT_ACCELERATION = 10.0  # °/s²
SPEED_OVERRIDE = 0.8       # 控制箱速度倍率，手动伺服和 ORA 共用


HELP = f"""
enable                         使能
disable                        失能
state                          读取使能、运动、错误状态
pose                           读取关节角、TCP 位姿和坐标系配置
drag_on                        开启拖动示教，可用手拖动机械臂
drag_off                       关闭拖动示教
servo HZ LOOKAHEAD [GAIN]      启动伺服；周期模式自动填入 1/HZ
joint [J1 J2 J3 J4 J5 J6 [V]]  关节目标，V 为最大角速度（°/s），默认 10
tcp [X Y Z Rx Ry Rz [V]]       TCP 目标，V 为最大平移速度（mm/s），默认 30
stop                           停止发目标，并发送 GrpStop 关闭伺服
help                           显示命令
quit                           退出

例如 servo 50 0.05：50 Hz，前瞻 0.05 s，StartServo 的周期填 0.02 s。
例如 servo 250 0.05 8000：250 Hz，前瞻 0.05 s，刚度增益 8000。
启动伺服时将控制箱速度倍率设为 {SPEED_OVERRIDE:.0%}。
伺服启动后保持当前关节角；joint/tcp 不填目标时保持当前值。
移动时先按速度、加速度生成起停平滑的中间点，再逐点发送，完成后保持终点。
TCP 平移加速度为 20 mm/s²，姿态角各分量速度为 10°/s、加速度为 10°/s²。
关节加速度为 10°/s²。姿态角按各分量插值。
上一段轨迹下发完成后再设置新目标；stop 可中断当前运动。
连续发包仅打印轨迹首尾包及其回复。
"""


def motion_time(distance, speed, acceleration):
    """五次平滑曲线的时长，同时满足设定的最大速度和加速度。"""
    return max(1.875 * distance / speed, math.sqrt(10 / math.sqrt(3) * distance / acceleration))


def trajectory_points(start, goal, steps):
    """逐点平滑走到终点，起点和终点的指令速度、加速度均为零。"""
    for step in range(steps):
        u = step / steps
        blend = 10 * u**3 - 15 * u**4 + 6 * u**5
        yield [a + (b - a) * blend for a, b in zip(start, goal)], False
    while True:
        yield list(goal), True


class RobotCommands:
    def __init__(self, ip, port):
        self.connection = socket.create_connection((ip, port), timeout=5)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.io_lock = threading.RLock()
        self.buffer = b""
        self.finished = threading.Event()
        self.worker = None
        self.target = None
        self.ucs = []
        self.tcp = []
        self.hz = 0
        self.moving = False

    def request(self, command, *fields, show=True):
        """发送一条命令，收完整条回复后再允许发送下一条。"""
        message = ",".join(str(value) for value in (command, *fields)) + ",;"
        with self.io_lock:
            if show:
                print(f"发送：{message}", flush=True)
            self.connection.sendall(message.encode("utf-8"))
            while b";" not in self.buffer:
                chunk = self.connection.recv(4096)
                if not chunk:
                    raise EOFError("控制箱关闭了连接")
                self.buffer += chunk
            reply, self.buffer = self.buffer.split(b";", 1)
            reply = reply.decode("utf-8") + ";"
            if show:
                print(f"回复：{reply}", flush=True)
        result = reply.split(",")
        if result[1] != "OK":
            raise RuntimeError(reply)
        return result[2:-1]

    def read_pose(self):
        return [float(value) for value in self.request("ReadActPos", 0)]

    def start_servo(self, hz, lookahead, gain=None):
        if self.worker is not None:
            self.stop_servo()
        pose = self.read_pose()
        self.tcp, self.ucs = pose[12:18], pose[18:24]
        self.hz = hz
        self.moving = False
        self.target = ("PushServoJ", trajectory_points(pose[:6], pose[:6], 0), threading.Event())
        period_or_gain = 1 / hz if gain is None else gain
        self.request("SetOverride", 0, SPEED_OVERRIDE)
        self.request("StartServo", 0, period_or_gain, lookahead)
        self.finished.clear()
        self.worker = threading.Thread(target=self.stream_targets, args=(hz,), daemon=True)
        self.worker.start()
        print(f"设定伺服目标发送频率：{hz:g} Hz；当前保持原关节角。", flush=True)

    def stream_targets(self, hz):
        try:
            while not self.finished.is_set():
                with self.io_lock:
                    cycle_started = time.perf_counter()
                    command, points, sent = self.target
                    values, last = next(points)
                    if command == "PushServoP":
                        values += self.ucs + self.tcp
                    show = not sent.is_set() or (last and self.moving)
                    try:
                        self.request(command, 0, *values, show=show)
                    finally:
                        sent.set()
                    if last and self.moving:
                        self.moving = False
                        print("轨迹目标已下发完成，继续保持终点。", flush=True)
                self.finished.wait(max(0, cycle_started + 1 / hz - time.perf_counter()))
        except (OSError, EOFError, RuntimeError) as error:
            with self.io_lock:
                self.finished.set()
                self.moving = False
                self.target[2].set()
            print(f"伺服发送结束：{error}", flush=True)

    def set_target(self, command, values):
        with self.io_lock:
            if self.worker is None or self.finished.is_set():
                raise ValueError("先用 servo 启动伺服。")
            if self.moving:
                raise ValueError("上一段轨迹仍在下发；等完成后再改目标，或用 stop 中断。")
            if values and len(values) not in (6, 7):
                raise ValueError("填写六个目标值，可在末尾追加最大移动速度。")
            speed = TCP_SPEED if command == "PushServoP" else JOINT_SPEED
            if len(values) == 7:
                speed = values[6]
            if speed <= 0:
                raise ValueError("最大移动速度必须大于 0。")
            pose = self.read_pose()
            start = pose[6:12] if command == "PushServoP" else pose[:6]
            goal = values[:6] if values else start
            if command == "PushServoP":
                self.tcp, self.ucs = pose[12:18], pose[18:24]
                linear_time = motion_time(math.dist(start[:3], goal[:3]), speed, TCP_ACCELERATION)
                angular_distance = max(abs(b - a) for a, b in zip(start[3:], goal[3:]))
                angular_time = motion_time(angular_distance, ANGULAR_SPEED, ANGULAR_ACCELERATION)
                duration = max(linear_time, angular_time)
            else:
                distance = max(abs(b - a) for a, b in zip(start, goal))
                duration = motion_time(distance, speed, JOINT_ACCELERATION)
            steps = math.ceil(duration * self.hz)
            sent = threading.Event()
            self.moving = steps > 0
            self.target = (command, trajectory_points(start, goal, steps), sent)
            print(f"规划目标：{goal}；轨迹时长约 {steps / self.hz:.2f} s。", flush=True)
        sent.wait()

    def stop_servo(self):
        self.finished.set()
        if self.worker is not None:
            self.worker.join()
            self.worker = None
        self.moving = False
        self.request("GrpStop", 0)


def main(*, default_ip="192.168.0.10", default_port=10003, description=__doc__):
    parser = argparse.ArgumentParser(
        description=description, epilog=HELP, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--ip", default=default_ip)
    parser.add_argument("--port", type=int, default=default_port)
    args = parser.parse_args()
    robot = RobotCommands(args.ip, args.port)
    print(f"已连接：{args.ip}:{args.port}")
    print(HELP)
    try:
        while True:
            words = input(f"{args.port}> ").replace(",", " ").split()
            if not words:
                continue
            command, *params = words
            try:
                if command == "enable":
                    robot.request("GrpEnable", 0)
                elif command == "disable":
                    if robot.worker is not None:
                        robot.stop_servo()
                    robot.request("GrpDisable", 0)
                elif command == "state":
                    state = robot.request("ReadRobotState", 0)
                    print(f"使能={state[1]}，运动={state[0]}，错误标志={state[2]}，错误码={state[3]}")
                elif command == "pose":
                    pose = robot.read_pose()
                    print("关节角 J1～J6（°）：", *pose[:6])
                    print("TCP 位姿（mm、°）：", *pose[6:12])
                    print("工具坐标配置：", *pose[12:18])
                    print("用户坐标配置：", *pose[18:24])
                elif command == "drag_on":
                    if robot.worker is not None:
                        robot.stop_servo()
                    robot.request("GrpOpenFreeDriver", 0)
                elif command == "drag_off":
                    robot.request("GrpCloseFreeDriver", 0)
                elif command == "servo":
                    robot.start_servo(*map(float, params))
                elif command in ("joint", "tcp"):
                    name = "PushServoJ" if command == "joint" else "PushServoP"
                    robot.set_target(name, list(map(float, params)))
                elif command == "stop":
                    robot.stop_servo()
                elif command == "help":
                    print(HELP)
                elif command == "quit":
                    break
                else:
                    print("输入 help 查看命令。")
            except (ValueError, TypeError, RuntimeError) as error:
                print(f"命令未完成：{error}")
    except (KeyboardInterrupt, EOFError):
        print("\n结束测试。")
    finally:
        try:
            if robot.worker is not None:
                robot.stop_servo()
        finally:
            robot.connection.close()


if __name__ == "__main__":
    main()
