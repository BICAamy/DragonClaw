"""ChArUco 标定板生成与手眼标定。

    python -m dragonclaw.calib.charuco board                       生成腕部标定板
    python -m dragonclaw.calib.charuco board-global                生成全局标定板
    sudo "$(which python)" -m dragonclaw.calib.charuco wrist --serial 252222300139   腕部 D455
    sudo "$(which python)" -m dragonclaw.calib.charuco global --serial 262522300430  全局 D455

单独接入要标定的相机，或加 --serial 指定序列号。
按键：空格 保存一组 | S 求解并保存 | V 打印 0 号角点在基座下的坐标 | Esc 退出
"""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROBOT_IP = "192.168.0.10"
HELD_OUT = 5                    # 最后 5 组不参与求解，只用来检查

WRIST_BOARD = dict(squares_x=7, squares_y=5, square_mm=20.0, marker_mm=15.0, dictionary="DICT_5X5_100")
GLOBAL_BOARD = dict(squares_x=9, squares_y=7, square_mm=25.0, marker_mm=18.0, dictionary="DICT_5X5_100")


# ---------------- 通用小工具 ----------------

def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation).reshape(3)
    return matrix


def give_back_to_user(path):
    """用 sudo 运行时，把新建的文件/目录还给当前用户，之后不用 sudo 也能改。"""
    if "SUDO_UID" in os.environ:
        os.chown(path, int(os.environ["SUDO_UID"]), int(os.environ["SUDO_GID"]))


def make_directory(path):
    """创建缺少的目录，只调整新建目录的所有者。"""
    path = Path(path)
    if not path.exists():
        make_directory(path.parent)
        path.mkdir()
        give_back_to_user(path)


def write_text(path, text):
    path = Path(path)
    path.write_text(text, encoding="utf-8")
    give_back_to_user(path)


# ---------------- 标定板 ----------------

def board_parameters(args):
    return {
        "squares_x": args.squares_x, "squares_y": args.squares_y,
        "square_mm": args.square_mm, "marker_mm": args.marker_mm,
        "dictionary": args.dictionary,
    }


def make_board(args):
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dictionary))
    return cv2.aruco.CharucoBoard(
        (args.squares_x, args.squares_y), args.square_mm, args.marker_mm, dictionary
    )


def generate_board(args):
    from PIL import Image
    from reportlab.lib.pagesizes import A4, landscape
    from reportlab.lib.units import mm
    from reportlab.lib.utils import ImageReader
    from reportlab.pdfgen import canvas

    board = make_board(args)
    width_mm = args.squares_x * args.square_mm
    height_mm = args.squares_y * args.square_mm
    page_width, page_height = landscape(A4)
    if width_mm * mm > page_width - 20 * mm or height_mm * mm > page_height - 30 * mm:
        raise ValueError("标定板超出 A4 横向页面，请减小格数或方格尺寸。")
    image = board.generateImage((round(width_mm * 10), round(height_mm * 10)))
    destination = Path(args.output)
    make_directory(destination)
    cv2.imwrite(str(destination / "charuco.png"), image)
    give_back_to_user(destination / "charuco.png")

    pdf = canvas.Canvas(str(destination / "charuco.pdf"), pagesize=landscape(A4))
    pdf.drawImage(
        ImageReader(Image.fromarray(image)),
        (page_width - width_mm * mm) / 2, (page_height - height_mm * mm) / 2,
        width=width_mm * mm, height=height_mm * mm,
    )
    pdf.setFont("Helvetica", 9)
    pdf.drawString(
        15 * mm, page_height - 12 * mm,
        f"ChArUco {args.squares_x}x{args.squares_y}; square {args.square_mm:g} mm; "
        f"marker {args.marker_mm:g} mm; {args.dictionary}; print at 100%",
    )
    x, y = 30 * mm, 10 * mm                       # 100 mm 标尺，打印后用尺子核对
    pdf.line(x, y, x + 100 * mm, y)
    for end in (x, x + 100 * mm):
        pdf.line(end, y - 2 * mm, end, y + 2 * mm)
    pdf.drawString(x, y + 3 * mm, "100 mm")
    pdf.save()
    give_back_to_user(destination / "charuco.pdf")
    write_text(destination / "board.json", json.dumps(board_parameters(args), indent=2) + "\n")
    print(f"已生成：{destination / 'charuco.pdf'}（A4 横向、100% 实际大小打印）")
    print(f"图案区域：{width_mm:g} × {height_mm:g} mm")


# ---------------- 机械臂 ----------------

def read_base_flange(cps):
    """法兰在基座下的 4×4 位姿（mm）。用零 TCP、零 UCS 做正运动学，不受示教器当前 TCP 影响。"""
    def read(function, *args):
        values = []
        code = function(*args, values)
        if code:
            raise RuntimeError(f"{function.__name__} 失败，错误码 {code}")
        return [float(value) for value in values]

    joints = read(cps.HRIF_ReadActJointPos, 0, 0)
    pose = read(cps.HRIF_GetForwardKin, 0, 0, joints, [0.0] * 6, [0.0] * 6)
    w, x, y, z = read(cps.HRIF_RPY2Quaternion, 0, *pose[3:6])
    return transform(Rotation.from_quat([x, y, z, w]).as_matrix(), pose[:3])


# ---------------- 看板子：求板子在相机里的位姿 ----------------

def estimate_board(rs, intrinsics, board, detector, image):
    """返回 (T_camera_board, 重投影误差px, 角点, 编号)；看不到足够角点时返回 None。

    用 RealSense SDK 按当前相机的畸变模型校正角点，再交给 OpenCV solvePnP。
    """
    corners, ids, _, _ = detector.detectBoard(image)
    if ids is None or len(ids) < 6 or board.checkCharucoCornersCollinear(ids):
        return None
    object_points, image_points = board.matchImagePoints(corners, ids)
    object_points = object_points.reshape(-1, 3).astype(np.float64)
    camera_matrix = np.array([
        [intrinsics.fx, 0, intrinsics.ppx],
        [0, intrinsics.fy, intrinsics.ppy],
        [0, 0, 1],
    ])
    rays = np.array([
        rs.rs2_deproject_pixel_to_point(intrinsics, [float(u), float(v)], 1.0)
        for u, v in image_points.reshape(-1, 2)
    ])
    undistorted = rays[:, :2] / rays[:, 2:3] * [intrinsics.fx, intrinsics.fy] + [intrinsics.ppx, intrinsics.ppy]
    ok, rvec, tvec = cv2.solvePnP(object_points, undistorted, camera_matrix, None)
    if not ok:
        return None
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, None)
    rms = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - undistorted) ** 2, axis=1))))
    return transform(cv2.Rodrigues(rvec)[0], tvec), rms, corners, ids


# ---------------- 求解与检查 ----------------

def robot_side(mode, base_flange):
    """腕部直接用 T_base_flange；全局（眼在手外）按 OpenCV 约定要取逆。"""
    return [np.linalg.inv(t) for t in base_flange] if mode == "global" else base_flange


def solve_handeye(mode, base_flange, camera_board):
    robot = robot_side(mode, base_flange)
    rotation, translation = cv2.calibrateHandEye(
        [t[:3, :3] for t in robot], [t[:3, 3:4] for t in robot],
        [t[:3, :3] for t in camera_board], [t[:3, 3:4] for t in camera_board],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    return transform(rotation, translation)


def validation_report(mode, base_flange, camera_board, extrinsic):
    """板子是固定的：每一组算出的“板子位置”都应该相同。用求解组的平均值去比最后 5 组。"""
    fixed = [g @ extrinsic @ c for g, c in zip(robot_side(mode, base_flange), camera_board)]
    training = fixed[:-HELD_OUT]
    reference_position = np.mean([t[:3, 3] for t in training], axis=0)
    reference_rotation = Rotation.from_matrix(np.stack([t[:3, :3] for t in training])).mean()
    position_errors = [float(np.linalg.norm(t[:3, 3] - reference_position)) for t in fixed[-HELD_OUT:]]
    angle_errors = [
        float(np.degrees((reference_rotation.inv() * Rotation.from_matrix(t[:3, :3])).magnitude()))
        for t in fixed[-HELD_OUT:]
    ]
    return {
        "position_errors_mm": position_errors, "rotation_errors_deg": angle_errors,
        "max_position_error_mm": max(position_errors), "max_rotation_error_deg": max(angle_errors),
    }


def save_result(args, metadata, samples, directory):
    robot = [np.array(s["T_base_flange"]) for s in samples]
    target = [np.array(s["T_camera_board"]) for s in samples]
    extrinsic = solve_handeye(args.mode, robot[:-HELD_OUT], target[:-HELD_OUT])
    report = validation_report(args.mode, robot, target, extrinsic)

    output = Path(args.output)
    make_directory(output.parent)
    calibration = (yaml.safe_load(output.read_text()) if output.exists() else None) or {}
    name = "T_base_global" if args.mode == "global" else "T_flange_wrist"
    calibration[args.mode] = {
        **metadata, name: extrinsic.tolist(), "training_count": len(samples) - HELD_OUT,
        "validation": report, "data_directory": str(directory),
    }
    write_text(output, yaml.safe_dump(calibration, sort_keys=False, allow_unicode=True))

    np.set_printoptions(precision=3, suppress=True)
    print(f"\n{name}（单位 mm）：\n{extrinsic}")
    print(f"相机原点在{'基座' if args.mode == 'global' else '法兰'}坐标系下的位置：{extrinsic[:3, 3]} mm")
    print("检查组（最后 5 组）位置误差 mm：", np.round(report["position_errors_mm"], 2))
    print("检查组（最后 5 组）角度误差 °：", np.round(report["rotation_errors_deg"], 2))
    passed = report["max_position_error_mm"] <= 3 and report["max_rotation_error_deg"] <= 1
    print("结论：", "达标（≤3 mm、≤1°）" if passed else "未达标：再补采 5～10 组姿态变化更大的数据后重新按 S")
    print(f"已写入：{output}\n")
    return extrinsic


# ---------------- 采集主循环 ----------------

def color_config(rs, context, serial):
    config = rs.config()
    if serial:
        config.enable_device(serial)
    else:
        # 开流前只数设备，避免在 macOS 上为读取序列号额外打开一次相机。
        count = len(context.query_devices())
        if count != 1:
            raise SystemExit(f"检测到 {count} 台相机。请单独接入要标定的相机，或用 --serial 指定序列号。")
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    return config


def collect(args):
    import pyrealsense2 as rs
    from dragonclaw.robot.CPS import CPSClient

    context = rs.context()
    config = color_config(rs, context, args.serial)
    board = make_board(args)
    detector = cv2.aruco.CharucoDetector(board)
    corner0 = np.r_[board.getChessboardCorners()[0], 1.0]

    cps = CPSClient()
    code = cps.HRIF_Connect(0, args.robot_ip, args.robot_port)
    if code:
        raise RuntimeError(f"连接机械臂 {args.robot_ip}:{args.robot_port} 失败，错误码 {code}")

    pipeline = rs.pipeline(context)
    profile = pipeline.start(config)
    serial = profile.get_device().get_info(rs.camera_info.serial_number)
    print(f"标定 {args.mode}，相机序列号 {serial}")
    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()

    directory = Path(args.data_dir) / args.mode / datetime.now().strftime("%Y%m%d_%H%M%S")
    make_directory(directory)
    metadata = {
        "mode": args.mode, "serial": serial, "board": board_parameters(args),
        "width": intr.width, "height": intr.height,
        "K": [[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]],
        "distortion_model": str(intr.model), "coeffs": list(intr.coeffs),
        "translation_unit": "mm", "camera_frame": "color_optical",
    }
    write_text(directory / "camera.json", json.dumps(metadata, indent=2) + "\n")

    samples, extrinsic = [], None
    print(f"标定板 {args.squares_x}×{args.squares_y} 格，方格 {args.square_mm:g} mm，"
          f"标记 {args.marker_mm:g} mm，{args.dictionary}")
    print("已连接机械臂和相机。按键：空格 保存 | S 求解 | V 打印0号角点 | Esc 退出")
    print(f"数据保存在：{directory}")
    try:
        while True:
            frame = pipeline.wait_for_frames().get_color_frame()
            image = np.asanyarray(frame.get_data()).copy()
            estimate = estimate_board(rs, intr, board, detector, image)
            view = image.copy()
            if estimate is not None:
                camera_board, rms, corners, ids = estimate
                # OpenCV 5 检测返回 (N, 2)，绘图时每对 (x, y) 要作为一个双通道点。
                cv2.aruco.drawDetectedCornersCharuco(view, corners.reshape(-1, 1, 2), ids)
                point = camera_board @ corner0
                pixel = rs.rs2_project_point_to_pixel(intr, (point[:3] / 1000.0).tolist())
                cv2.circle(view, tuple(np.rint(pixel).astype(int)), 9, (255, 0, 0), 2)
                label, color = f"saved={len(samples)}  error={rms:.2f}px  dist={point[2]:.0f}mm", (0, 160, 0)
            else:
                label, color = f"saved={len(samples)}  board not found", (0, 0, 255)
            cv2.putText(view, label, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)
            cv2.imshow("ChArUco calibration", view)
            key = cv2.waitKey(1) & 0xFF

            if key == 27:
                break
            if key == 32:
                if estimate is None:
                    print("没看到标定板，没保存。")
                    continue
                base_flange = read_base_flange(cps)
                filename = f"{len(samples):03d}.png"
                cv2.imwrite(str(directory / filename), image)
                give_back_to_user(directory / filename)
                samples.append({
                    "image": filename, "frame_timestamp_ms": float(frame.get_timestamp()),
                    "T_base_flange": base_flange.tolist(),
                    "T_camera_board": camera_board.tolist(), "reprojection_rms_px": rms,
                })
                write_text(directory / "samples.json", json.dumps(samples, indent=2) + "\n")
                print(f"已保存第 {len(samples)} 组（重投影误差 {rms:.2f} px）")
            if key in (ord("s"), ord("S")):
                if len(samples) < HELD_OUT + 10:
                    print(f"至少需要 {HELD_OUT + 10} 组，现在 {len(samples)} 组。")
                    continue
                extrinsic = save_result(args, metadata, samples, directory)
            if key in (ord("v"), ord("V")) and estimate is not None:
                if extrinsic is None:
                    print("先按 S 求解，再按 V。")
                    continue
                base_camera = extrinsic if args.mode == "global" else read_base_flange(cps) @ extrinsic
                point_base = base_camera @ camera_board @ corner0
                print("蓝圈角点在基座下的 XYZ（mm）：", np.round(point_base[:3], 1).tolist())
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()
        cps.HRIF_DisConnect(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="mode", required=True)
    for mode, board in (
        ("board", WRIST_BOARD),
        ("board-global", GLOBAL_BOARD),
        ("wrist", WRIST_BOARD),
        ("global", GLOBAL_BOARD),
    ):
        command = commands.add_parser(mode)
        command.add_argument("--squares-x", type=int)
        command.add_argument("--squares-y", type=int)
        command.add_argument("--square-mm", type=float)
        command.add_argument("--marker-mm", type=float)
        command.add_argument("--dictionary")
        command.set_defaults(**board)
        if mode.startswith("board"):
            command.set_defaults(run=generate_board)
            command.add_argument("--output", default=f"data/calibration/{mode}")
            continue
        command.set_defaults(run=collect)
        command.add_argument("--serial", help="单台相机自动读取。多台相机用 rs_receive --list 查看序列号")
        command.add_argument("--robot-ip", default=ROBOT_IP)
        command.add_argument("--robot-port", type=int, default=10003)
        command.add_argument("--data-dir", default="data/calibration")
        command.add_argument("--output", default="configs/calib.yaml")
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
