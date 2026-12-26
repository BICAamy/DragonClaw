"""通过 E05-Pro 控制箱的 TCP 10003 端口读写末端 PGC-50-35 夹爪。"""

import argparse
import time
from contextlib import closing
from typing import NamedTuple

from .send_commands import RobotCommands


HELP = """
state                     读取初始化状态、实际开口和夹持状态
init                      回零，默认向张开方向运动
force N                   设置夹持力（20～100%）
speed N                   设置速度（1～100%）
move 位置 [力 [速度]]      设置开口（0 全闭，500 半开，1000 全开）
open                      全开
close                     夹取，目标位置为 0
help                      显示命令
quit                      退出
"""


class GripperState(NamedTuple):
    initialized: bool
    status: int      # 0 运动中，1 到位且未夹物，2 夹住，3 掉落
    position: int    # 实际开口，单位为全行程的千分之一


class Gripper:
    def __init__(self, robot: RobotCommands, device_id: int = 1):
        self.robot = robot
        self.device_id = device_id

    def _write(self, address: int, value: int):
        # 机器人编号、夹爪站号、功能码、起始地址、数量、写入值。
        self.robot.request("WriteHoldingRegisters", 0, self.device_id, 6, address, 1, value)

    def read_state(self, *, show=True) -> GripperState:
        """由控制箱一次读取末端夹爪的 0x0200～0x0202。"""
        values = self.robot.request(
            "ReadHoldingRegisters", 0, self.device_id, 3, 0x0200, 3, show=show
        )
        initialized, status, position = map(int, values)
        return GripperState(initialized == 1, status, position)

    def _wait(self, done, timeout: float) -> GripperState:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.05)
            state = self.read_state(show=False)
            if done(state):
                return state
        raise TimeoutError("等待夹爪动作完成超时")

    def initialize(self) -> GripperState:
        self._write(0x0100, 1)
        return self._wait(lambda s: s.initialized, 5)

    def configure(self, *, force: int | None = None, speed: int | None = None):
        """只更新传入的参数，力和速度均按百分比设置。"""
        if force is not None and not 20 <= force <= 100:
            raise ValueError("夹持力范围为 20～100%")
        if speed is not None and not 1 <= speed <= 100:
            raise ValueError("速度范围为 1～100%")
        if force is not None:
            self._write(0x0101, force)
        if speed is not None:
            self._write(0x0104, speed)

    def move(
        self, position: int, force: int | None = None, speed: int | None = None
    ) -> GripperState:
        """写入目标位置即开始运动，因此先设置力和速度。"""
        if not 0 <= position <= 1000:
            raise ValueError("开口范围为 0～1000")
        self.configure(force=force, speed=speed)
        before = self.read_state(show=False)
        self._write(0x0103, position)
        # 写入后可能仍读到上一次的到位反馈。短行程也可能跳过“运动中”。
        return self._wait(lambda s: s.initialized and s.status in (1, 2, 3)
                          and (s != before or s.position == position), 60)


def show_state(state: GripperState, *, gripping=False):
    if not state.initialized:
        print(f"未初始化  位置原值={state.position}  状态原值={state.status}")
        return
    labels = {0: "运动中", 1: "夹空" if gripping else "已到位，未夹物", 2: "夹住", 3: "掉落"}
    label = labels.get(state.status, "未知")
    print(f"已初始化  实际开口={state.position}/1000  状态={state.status}（{label}）")


def console(gripper: Gripper):
    print(HELP)
    state = gripper.read_state()
    show_state(state)
    while True:
        try:
            match input("PGC> ").split():
                case []:
                    continue
                case ["quit"]:
                    return
                case ["help"]:
                    print(HELP)
                case ["state"]:
                    state = gripper.read_state()
                    show_state(state)
                case ["init"]:
                    state = gripper.initialize()
                    show_state(state)
                case _ if not state.initialized:
                    print("请先输入 init 回零。")
                case ["force", value]:
                    gripper.configure(force=int(value))
                    print(f"夹持力={value}%")
                case ["speed", value]:
                    gripper.configure(speed=int(value))
                    print(f"速度={value}%")
                case ["open"]:
                    show_state(gripper.move(1000))
                case ["close"]:
                    show_state(gripper.move(0), gripping=True)
                case ["move", value, *settings] if len(settings) <= 2:
                    position = int(value)
                    state = gripper.move(position, *map(int, settings))
                    show_state(state, gripping=position == 0)
                case _:
                    print("输入 help 查看命令。")
        except (ValueError, RuntimeError, TimeoutError) as error:
            print(f"命令未完成：{error}")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, epilog=HELP, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--ip", default="192.168.0.10", help="控制箱 IP，默认 192.168.0.10")
    parser.add_argument("--port", type=int, default=10003, help="控制箱命令端口，默认 10003")
    parser.add_argument("--id", type=int, default=1, help="夹爪站号，默认 1")
    parser.add_argument("--state", action="store_true", help="只读一次夹爪状态并退出")
    args = parser.parse_args()

    robot = RobotCommands(args.ip, args.port)
    with closing(robot.connection):
        gripper = Gripper(robot, args.id)
        if args.state:
            show_state(gripper.read_state())
            return
        print(f"已连接控制箱 {args.ip}:{args.port}，夹爪站号 {args.id}")
        try:
            console(gripper)
        except (KeyboardInterrupt, EOFError):
            print()


if __name__ == "__main__":
    main()
