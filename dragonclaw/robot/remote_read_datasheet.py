"""在服务器接收经 Mac SSH 转发的 E05-Pro DataSheet。

Mac 上执行，保持终端打开：
    ssh -NT -R 127.0.0.1:11004:192.168.0.10:10004 5090

服务器上进入仓库根目录后执行：
    python -m dragonclaw.robot.remote_read_datasheet --frames 20

数据路径：机械臂 10004 → Mac → SSH → 服务器 127.0.0.1:11004。
"""

import argparse
import json
import socket
import statistics
import struct
import time


def receive_exact(connection, size):
    """TCP 一次 recv 不一定返回完整包，循环读满指定字节数。"""
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise EOFError("DataSheet 连接已关闭")
        data.extend(chunk)
    return bytes(data)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--ip", default="127.0.0.1", help="服务器上的 SSH 转发入口地址")
    parser.add_argument("--port", type=int, default=11004, help="服务器上的 SSH 转发入口端口")
    parser.add_argument("--frames", type=int, default=20, help="接收帧数")
    args = parser.parse_args()

    received_times = []
    packets = []
    with socket.create_connection((args.ip, args.port), timeout=10) as connection:
        print(f"已连接转发入口：{args.ip}:{args.port}，接收 {args.frames} 帧……", flush=True)
        for index in range(args.frames):
            header = receive_exact(connection, 12)
            magic, total_size, json_size = struct.unpack("<4sII", header)
            payload = receive_exact(connection, total_size - 12)
            received_times.append(time.perf_counter())
            packets.append(json.loads(payload[:json_size]))
            if index == 0:
                first_header = header

    magic, total_size, json_size = struct.unpack("<4sII", first_header)
    print("首帧包头 HEX：", first_header.hex(" "))
    print(f"magic={magic.decode()}，总长={total_size}，JSON长度={json_size}，小端序")
    print("首帧完整 JSON：")
    print(json.dumps(packets[0], ensure_ascii=False, indent=2))
    print(f"接收帧数：{len(packets)}")

    if len(received_times) > 1:
        intervals = [(b - a) * 1000 for a, b in zip(received_times, received_times[1:])]
        average_ms = statistics.mean(intervals)
        print(f"服务器平均收帧间隔：{average_ms:.3f} ms，频率：{1000 / average_ms:.2f} Hz")
        print(f"服务器收帧间隔范围：{min(intervals):.3f}～{max(intervals):.3f} ms")


if __name__ == "__main__":
    main()
