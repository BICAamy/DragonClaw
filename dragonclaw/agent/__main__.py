"""服务器执行 python -m dragonclaw.agent register 或 propose。"""

import argparse
import json
from pathlib import Path

import httpx

from .models import KEY_FILE, PROFILES, ROOT, propose, register
from .skills import gateway, observation_feedback


def picture(view, source):
    if source == "latest":
        files = (ROOT / "data/observations").glob(f"{view}_*/rgb.png")
        path = max(files, key=lambda f: f.parent.name, default=None)
        if not path:
            raise ValueError(f"没有 {view} 图片，请先运行 python -m dragonclaw.skills observe {view}")
        return path
    path = Path(source)
    return path / "rgb.png" if path.is_dir() else path


def main():
    parser = argparse.ArgumentParser(prog="python -m dragonclaw.agent", description="Step 5　查看下一步技能调用")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("register", help="注册三份 ORA 模型配置，查看六个工具")
    p = sub.add_parser("propose", help="用已有图片询问模型，不执行动作")
    p.add_argument("--provider-profile", choices=PROFILES, required=True)
    p.add_argument("--wrist", required=True, help="腕部图片、观测目录或 latest")
    p.add_argument("--global", dest="global_image", help="全局图片、观测目录或 latest")
    p.add_argument("--instruction", default="请定位器械 tool2。", help="本次任务")
    p.add_argument("--history", type=Path, help="历史技能反馈 JSON 数组")
    p.add_argument("--detections", type=Path, help="按器械编号索引的模块 A 识别结果 JSON")
    args = parser.parse_args()

    if args.command == "register":
        print("ORA 配置", register())
        print("在线模型密钥文件", KEY_FILE)
        print("模型", ", ".join(PROFILES))
        print("技能", ", ".join(t["function"]["name"] for t in gateway().definitions()))
        return

    wrist = picture("wrist", args.wrist)
    other = picture("global", args.global_image) if args.global_image else None
    history = json.loads(args.history.read_text()) if args.history else []
    state = wrist.with_name("state.json")
    if not args.history and wrist.name == "rgb.png" and state.is_file():
        history = [observation_feedback(json.loads(state.read_text()))]
    if not isinstance(history, list):
        raise ValueError("--history 应为 JSON 数组")
    print(args.provider_profile, "腕部图", wrist, flush=True)
    if other:
        print("全局图", other, flush=True)
    result = propose(
        args.provider_profile, args.instruction, wrist=wrist, global_image=other, history=history,
        detections=json.loads(args.detections.read_text()) if args.detections else None,
    )
    print(json.dumps(result, ensure_ascii=False))
    print("仅返回技能调用，未执行")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, httpx.HTTPError) as exc:
        raise SystemExit(str(exc))
