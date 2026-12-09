"""接收 E05-Pro 的 DataSheet，打印首帧完整 JSON 和收包频率。"""

import argparse
import json
import socket
import statistics
import struct
import time


def receive_exact(connection, size):
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise EOFError("控制箱关闭了连接")
        data.extend(chunk)
    return bytes(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", default="192.168.0.10")
    parser.add_argument("--port", type=int, default=10004)
    parser.add_argument("--frames", type=int, default=20)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames 至少为 1")

    packets = []
    received_times = []
    with socket.create_connection((args.ip, args.port), timeout=5) as connection:
        print(f"已连接：{args.ip}:{args.port}，接收 {args.frames} 帧……", flush=True)
        for index in range(args.frames):
            header = receive_exact(connection, 12)
            # 2026-12-08 已确认当前控制箱使用小端序。
            magic, total_size, json_size = struct.unpack("<4sII", header)
            if magic != b"LTBR":
                raise ValueError(f"不是 DataSheet 包头：{header.hex(' ')}")
            payload = receive_exact(connection, total_size - 12)
            packets.append(json.loads(payload[:json_size]))
            received_times.append(time.perf_counter())
            if index == 0:
                first_header = header

    magic, total_size, json_size = struct.unpack("<4sII", first_header)
    print("首帧包头 HEX：", first_header.hex(" "))
    print(f"magic={magic.decode()}，总长={total_size}，JSON长度={json_size}，小端序")
    print("首帧完整 JSON：")
    print(json.dumps(packets[0], ensure_ascii=False, indent=2))

    if len(packets) > 1:
        intervals = [(b - a) * 1000 for a, b in zip(received_times, received_times[1:])]
        average_ms = statistics.mean(intervals)
        print(f"接收帧数：{len(packets)}")
        print(f"本机平均收帧间隔：{average_ms:.3f} ms，频率：{1000 / average_ms:.2f} Hz")
        print(f"本机收帧间隔范围：{min(intervals):.3f}～{max(intervals):.3f} ms")


if __name__ == "__main__":
    main()
