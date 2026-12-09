"""通过 10003 测试 E05-Pro 命令，打印发送报文和控制箱回复。"""

import argparse
import socket
import threading
import time


HELP = """
enable                         使能
disable                        失能
state                          读取使能、运动、错误状态
pose                           读取关节角、TCP 位姿和坐标系配置
servo HZ LOOKAHEAD [GAIN]      启动伺服；周期模式自动填入 1/HZ
joint [J1 J2 J3 J4 J5 J6]      更新关节目标（°）；不填则使用当前关节角
tcp [X Y Z Rx Ry Rz]           更新 TCP 目标（mm、°）；不填则使用当前位姿
stop                           停止发目标，并发送 GrpStop 关闭伺服
help                           显示命令
quit                           退出

例如 servo 50 0.05：50 Hz，前瞻 0.05 s，StartServo 的周期填 0.02 s。
例如 servo 250 0.05 8000：250 Hz，前瞻 0.05 s，刚度增益 8000。
伺服启动后保持当前关节角；joint/tcp 更新后，后台持续发送对应目标。
重复的伺服报文只打印第一包及其回复。
"""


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
        self.target = ("PushServoJ", pose[:6], threading.Event())
        period_or_gain = 1 / hz if gain is None else gain
        self.request("StartServo", 0, period_or_gain, lookahead)
        self.finished.clear()
        self.worker = threading.Thread(target=self.stream_targets, args=(hz,), daemon=True)
        self.worker.start()
        print(f"设定伺服目标发送频率：{hz:g} Hz；当前保持原关节角。", flush=True)

    def stream_targets(self, hz):
        deadline = time.perf_counter()
        try:
            while not self.finished.is_set():
                command, values, sent = self.target
                try:
                    self.request(command, 0, *values, show=not sent.is_set())
                finally:
                    sent.set()
                deadline = max(deadline + 1 / hz, time.perf_counter())
                self.finished.wait(max(0, deadline - time.perf_counter()))
        except (OSError, EOFError, RuntimeError) as error:
            with self.io_lock:
                self.finished.set()
                self.target[2].set()
            print(f"伺服发送结束：{error}", flush=True)

    def set_target(self, command, values):
        with self.io_lock:
            if self.worker is None or self.finished.is_set():
                raise ValueError("先用 servo 启动伺服。")
            if not values:
                pose = self.read_pose()
                values = pose[:6] if command == "PushServoJ" else pose[6:12]
            if len(values) != 6:
                raise ValueError("目标需要 6 个数值。")
            if command == "PushServoP":
                values = values + self.ucs + self.tcp
            sent = threading.Event()
            self.target = (command, values, sent)
        sent.wait()

    def stop_servo(self):
        self.finished.set()
        if self.worker is not None:
            self.worker.join()
            self.worker = None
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
