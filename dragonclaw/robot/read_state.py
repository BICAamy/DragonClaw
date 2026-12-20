"""连接 E05-Pro，读取一次关节角和当前 TCP 位姿。"""

import argparse

from .CPS import CPSClient


def show_limits(client):
    """只查询控制箱，不改参数。"""
    for read, label in (
        (client.HRIF_ReadMaxRange, "关节角（°）"),
        (client.HRIF_ReadJointMaxVel, "速度上限（°/s）"),
        (client.HRIF_ReadJointMaxAcc, "加速度上限（°/s²）"),
        (client.HRIF_ReadJointMaxJerk, "加加速度上限（°/s³）"),
    ):
        result = []
        code = read(0, 0, result)
        if code:
            print(f"{label} 未读到，SDK 返回码 {code}")
            continue
        values = list(map(float, result))
        if read == client.HRIF_ReadMaxRange:
            print("关节下限（°）", values[6:12])
            print("关节上限（°）", values[:6])
        else:
            print(label, values[:6])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", default="192.168.0.10")
    parser.add_argument("--port", type=int, default=10003)
    parser.add_argument("--limits", action="store_true", help="同时读取关节限位和运动参数")
    args = parser.parse_args()

    client = CPSClient()
    try:
        code = client.HRIF_Connect(0, args.ip, args.port)
        if code:
            raise RuntimeError(f"连接 {args.ip}:{args.port} 失败，SDK 返回码：{code}")
        print(f"已连接：{args.ip}:{args.port}")

        result = []
        code = client.HRIF_ReadActPos(0, 0, result)
        if code:
            raise RuntimeError(f"读取位姿失败，SDK 返回码：{code}")

        values = [float(value) for value in result]
        print("关节角 J1～J6（°）：", values[:6])
        print("当前 TCP 位姿 X/Y/Z/Rx/Ry/Rz（mm、°）：", values[6:12])
        print(f"当前工具坐标系配置（mm、°）:{values[12:18]}")
        print(f"当前用户坐标系配置（mm、°）:{values[18:]}")
        if args.limits:
            show_limits(client)
    finally:
        client.HRIF_DisConnect(0)


if __name__ == "__main__":
    main()
