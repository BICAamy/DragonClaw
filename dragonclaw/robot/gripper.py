"""通过 USB 转 RS485 控制 PGC-50-35 夹爪（Modbus RTU）。"""

import argparse
import time
from typing import NamedTuple

from pymodbus.client import ModbusSerialClient
from pymodbus.exceptions import ModbusException
from serial.tools import list_ports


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
    def __init__(self, port: str, device_id: int = 1, baudrate: int = 115200):
        self.client = ModbusSerialClient(port, baudrate=baudrate, timeout=0.5, retries=0)
        self.device_id = device_id

    def __enter__(self):
        self.client.connect()
        return self

    def __exit__(self, *exc):
        self.client.close()

    def _write(self, address: int, value: int):
        reply = self.client.write_register(address, value, device_id=self.device_id)
        if reply.isError():
            raise ModbusException(str(reply))

    def read_state(self) -> GripperState:
        """一次读取 0x0200～0x0202，返回夹爪的实时反馈。"""
        reply = self.client.read_holding_registers(0x0200, count=3, device_id=self.device_id)
        if reply.isError():
            raise ModbusException(str(reply))
        initialized, status, position = reply.registers
        return GripperState(initialized == 1, status, position)

    def _wait(self, done, timeout: float) -> GripperState:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.05)
            state = self.read_state()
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
        self._write(0x0103, position)
        return self._wait(lambda s: s.initialized and s.status != 0, 60)


def show_state(state: GripperState, *, gripping=False):
    if not state.initialized:
        print("未初始化，输入 init 回零。")
        return
    labels = ("运动中", "夹空" if gripping else "已到位，未夹物", "夹住", "掉落")
    print(f"已初始化  实际开口={state.position}/1000  状态={state.status}（{labels[state.status]}）")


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
        except (ValueError, TimeoutError, ModbusException) as error:
            print(f"命令未完成：{error}")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, epilog=HELP, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--list", action="store_true", help="列出串口")
    source.add_argument("--port", help="USB 转 RS485 串口，例如 /dev/cu.usbserial-1234")
    parser.add_argument("--id", type=int, default=1, help="夹爪站号，默认 1")
    parser.add_argument("--baudrate", type=int, default=115200, help="波特率，默认 115200")
    args = parser.parse_args()
    if args.list:
        for port in sorted(list_ports.comports()):
            print(port.device, port.description)
        return

    with Gripper(args.port, args.id, args.baudrate) as gripper:
        try:
            console(gripper)
        except (KeyboardInterrupt, EOFError):
            print()


if __name__ == "__main__":
    main()
