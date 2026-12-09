"""在服务器通过 Mac SSH 转发，测试 E05-Pro 的发包命令与回复。

Mac 上执行，保持终端打开：
    ssh -NT -R 127.0.0.1:11003:192.168.0.10:10003 5090

服务器上进入仓库根目录后执行：
    python -m dragonclaw.robot.remote_send_commands

命令路径：服务器 127.0.0.1:11003 → SSH → Mac → 机械臂 10003。
回复沿同一条连接返回服务器。
"""

from .send_commands import main as run_console


def main():
    run_console(default_ip="127.0.0.1", default_port=11003, description=__doc__)


if __name__ == "__main__":
    main()
