"""在服务器调用模块 C 技能。"""

import argparse
from importlib import import_module
from pathlib import Path

import numpy as np

from . import grasp, handover, inspect, load_observation, locate, observe, place, register_zone, teach
from .stations import NAMES
from .table import read_table, register_table
from ..robot.gripper import GripperState, show_state
from ..robot.ora_plan import add_target_args


def run_observe(args):
    obs = observe(args.view, goal=args.goal, delta=args.delta)
    height, width = obs["rgb"].shape[:2]
    valid = np.count_nonzero(obs["aligned_depth_m"]) / (width * height)
    print(f"{obs['view']}  {obs['serial']}  RGB-D {width}×{height}  有效深度 {valid:.1%}")
    print("关节角（°）", obs["joints_deg"])
    print("抓取中心 Base 位姿（mm、°）", *obs["grasp_pose"].round(3))
    show_state(GripperState(obs["gripper_initialized"], obs["gripper_status"], obs["position"]))
    print("保存目录", obs["scene"].parent)


def target_source(args, subject="一件器械"):
    obs = load_observation(args.scene) if args.scene else None
    if obs is None and args.bbox is None:
        print(f"请在 Mac 弹出的彩色图中框选{subject}，按回车确定", flush=True)
    return {"view": args.view, "observation": obs, "bbox": args.bbox}


def run_table(args):
    result = register_table(load_observation(args.scene) if args.scene else None)
    print(f"已登记桌面，识别到 {result['corners']} 个角点，重投影误差 {result['rms_px']:.3f} px")


def instrument_source(args):
    table = read_table() if args.table else None
    return {**target_source(args), "table": table}


def run_locate(args):
    target = locate(args.object_id, **instrument_source(args), rgb_only=args.rgb_only)
    source = target["source"]
    print("目标", target["object_id"])
    if source == "rgb":
        print("RGB 图像位置（像素）", *target["pixel"])
        yaw = target["image_yaw_deg"]
        print(f"图像长轴 {yaw}°" if yaw is not None else "图像长轴不明显")
        print(f"轮廓长 × 宽 {target['length_px']} × {target['width_px']} px。加 --table 可估计 Base 位置")
    else:
        if target["base_xyz_mm"] is not None:
            print("Base 实测表面点（mm）", *target["base_xyz_mm"])
            print(f"高出桌面 {target['height_mm']} mm，有效点 {target['point_count']}，"
                  f"距中心 {target['center_offset_mm']} mm，局部 Z 离散度 {target['local_z_mad_mm']} mm")
        if source != "depth":
            print("RGB 桌面投影中心 Base XY 估计（mm）", *target["center_xy_mm"])
        yaw = target["yaw_deg"]
        label = "实测" if source == "depth" else "桌面投影估计"
        angle = f"{yaw}°" if yaw is not None else "不明显"
        print(f"{label}长轴 {angle}，长 × 宽 {target['length_mm']} × {target['width_mm']} mm")
    print("保存目录", Path(target["scene"]).parent)


def run_grasp(args):
    result = grasp(args.object_id, **instrument_source(args), class_id=args.class_id, plan_only=args.plan_only)
    if args.plan_only:
        print("仅规划，未下发运动")
    else:
        state = {"grasped": "已夹住并提起", "empty": "夹空", "dropped": "器械掉落"}
        print(f"{state[result['status']]}，实际开口 {result['opening_mm']:.1f} mm")
    print("抓取记录", result["plan_id"])


def run_zone(args):
    zone = register_zone(args.zone, **target_source(args, "一块空白桌面"))
    print(f"已登记 {zone['name']}，中心 Base XYZ（mm）", *zone["center_mm"])


def run_place(args):
    result = place(args.zone, plan_only=args.plan_only, grasp_id=args.grasp_id)
    states = {"planned": "仅规划，未下发运动", "placed": "已松开并撤回",
              "dropped": "器械已掉落", "release_failed": "未确认松开到位"}
    print(states[result["status"]], "放置记录", result["plan_id"])


def run_teach(args):
    station = teach(args.name)
    print(f"已记录{NAMES[args.name]}，抓取中心 Base 位姿（mm、°）", *np.round(station["grasp_pose"], 3))


def recognizer(spec):
    module, _, name = spec.partition(":")
    try:
        fn = getattr(import_module(module), name)
    except (ImportError, AttributeError) as exc:
        raise argparse.ArgumentTypeError(f"无法加载识别器 {spec}，{exc}") from exc
    if not callable(fn):
        raise argparse.ArgumentTypeError("识别器应为 模块名:函数名")
    return fn


def run_inspect(args):
    result = inspect(args.view, expected_class_id=args.class_id, recognizer=args.recognizer,
                     plan_only=args.plan_only, grasp_id=args.grasp_id)
    print("检查记录", result["plan_id"])
    if result["status"] == "planned":
        print("仅规划，未下发运动或拍照")
    elif result["status"] == "dropped":
        print("器械已掉落")
    else:
        labels = {"unavailable": "未接入模块 A，未复核身份", "not_visible": "投影在画面外",
                  "not_found": "未检测到手中器械", "ambiguous": "识别结果不唯一",
                  "identified": "已识别，未指定期望类别", "matched": "类别一致", "mismatch": "类别不符"}
        print(f"仍夹住 {result['object_id']}，开口 {result['opening_mm']:.1f} mm，{labels[result['verification']]}")
        if result["predicted_class_id"]:
            print("期望类别", result["expected_class_id"] or "未指定", "识别类别", result["predicted_class_id"])
        print("复核照片", Path(result["scene"]).with_name("rgb.png"))


def run_handover(args):
    result = handover(plan_only=args.plan_only, grasp_id=args.grasp_id, from_inspect=args.from_inspect)
    states = {"planned": "仅规划，未下发运动或松爪", "waiting": "仍保持夹持，再次运行 handover 可继续交接",
              "released": "已确认接稳，夹爪已张开", "dropped": "器械已掉落", "release_failed": "未确认松开到位"}
    print(states[result["status"]], "交接记录", result["plan_id"])


def add_carry_args(command):
    command.add_argument("--plan-only", action="store_true", help="只规划，不下发动作")
    command.add_argument("--grasp-id", help="只规划时使用的抓取记录编号")


def add_source_args(target):
    source = target.add_mutually_exclusive_group()
    source.add_argument("--view", choices=("wrist", "global"), default="wrist", help="默认腕部相机")
    source.add_argument("--scene", type=Path, help="读取已保存的观察目录或 scene.npz")
    target.add_argument("--bbox", nargs=4, type=int, metavar=("X1", "Y1", "X2", "Y2"),
                        help="指定彩色图像素框，跳过手动画框")


def main():
    parser = argparse.ArgumentParser(prog="python -m dragonclaw.skills", description=__doc__)
    commands = parser.add_subparsers(required=True)
    camera = commands.add_parser("observe", help="拍摄 RGB-D 并读取机械臂、夹爪状态",
                                 description="默认原位拍摄。加 --goal 或 --delta 将执行真实机械臂运动。")
    camera.add_argument("view", choices=("wrist", "global"), default="wrist", nargs="?")
    add_target_args(camera, required=False)
    camera.set_defaults(run=run_observe)

    board = commands.add_parser("table", help="用腕部 RGB 拍摄平铺的 7×5 ChArUco 板，登记桌面")
    board.add_argument("--scene", type=Path, help="读取已保存的观察目录或 scene.npz")
    board.set_defaults(run=run_table)

    target = commands.add_parser("locate", help="框选器械并定位，机械臂保持原位")
    target.add_argument("object_id", help="器械实例编号，例如 tool1")
    add_source_args(target)
    target.add_argument("--rgb-only", action="store_true", help="只用彩色轮廓，忽略深度值")
    target.set_defaults(run=run_locate)

    pick = commands.add_parser("grasp", help="抓取平放的器械并上提",
                               description="默认执行真实抓取。加 --plan-only 只规划。")
    pick.add_argument("object_id", help="器械实例编号，例如 tool1")
    add_source_args(pick)
    for command in (target, pick):
        command.add_argument("--table", action="store_true", help="使用 table 命令登记的桌面")
    pick.add_argument("--class-id", help="D1 器械类别编号 01～16")
    pick.add_argument("--plan-only", action="store_true", help="只规划，不下发动作")
    pick.set_defaults(run=run_grasp)

    area = commands.add_parser("zone", help="框选桌面并登记放置区，机械臂保持原位")
    area.add_argument("zone", help="放置区名称，例如 tray")
    add_source_args(area)
    area.set_defaults(run=run_zone)

    put = commands.add_parser("place", help="放回原位或放到指定区域",
                              description="默认执行真实放置。加 --plan-only 只规划。")
    put.add_argument("zone", help="origin 表示原位，也可填已登记的放置区名称")
    add_carry_args(put)
    put.set_defaults(run=run_place)

    station = commands.add_parser("teach", help="空爪记录当前检查位或交接位，机械臂保持原位")
    station.add_argument("name", choices=NAMES)
    station.set_defaults(run=run_teach)

    check = commands.add_parser("inspect", help="持物到检查位，拍照并复核身份")
    add_carry_args(check)
    check.add_argument("--view", choices=("wrist", "global"), default="wrist")
    check.add_argument("--class-id", help="期望的 D1 类别编号，默认沿用抓取时的类别")
    check.add_argument("--recognizer", type=recognizer, metavar="MODULE:FUNCTION", help="模块 A 的识别函数")
    check.set_defaults(run=run_inspect)

    give = commands.add_parser("handover", help="持物到交接位，在 Mac 确认接稳后松爪")
    add_carry_args(give)
    give.add_argument("--from-inspect", help="只规划时从该检查记录的终点出发")
    give.set_defaults(run=run_handover)

    args = parser.parse_args()
    try:
        args.run(args)
    except (OSError, EOFError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
