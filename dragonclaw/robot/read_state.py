"""连接 E05-Pro，读取一次关节角和当前 TCP 位姿。"""

import argparse

from .CPS import CPSClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", default="192.168.0.10")
    parser.add_argument("--port", type=int, default=10003)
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
    finally:
        client.HRIF_DisConnect(0)


if __name__ == "__main__":
    main()
