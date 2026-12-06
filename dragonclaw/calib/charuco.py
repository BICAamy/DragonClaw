"""ChArUco board generation and read-only RealSense / E05-Pro hand-eye calibration."""

import argparse
from datetime import datetime
import json
from pathlib import Path
from zoneinfo import ZoneInfo

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation).reshape(3)
    return matrix


def solve_handeye(mode, base_flange, camera_board):
    robot = [np.linalg.inv(t) for t in base_flange] if mode == "global" else base_flange
    rotation, translation = cv2.calibrateHandEye(
        [t[:3, :3] for t in robot],
        [t[:3, 3:4] for t in robot],
        [t[:3, :3] for t in camera_board],
        [t[:3, 3:4] for t in camera_board],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    return transform(rotation, translation)


def fixed_board_transforms(mode, base_flange, camera_board, extrinsic):
    robot = [np.linalg.inv(t) for t in base_flange] if mode == "global" else base_flange
    return [g @ extrinsic @ c for g, c in zip(robot, camera_board)]


def validation_report(mode, base_flange, camera_board, extrinsic, held_out=5):
    fixed = fixed_board_transforms(mode, base_flange, camera_board, extrinsic)
    training = fixed[:-held_out]
    reference_position = np.mean([t[:3, 3] for t in training], axis=0)
    reference_rotation = Rotation.from_matrix(
        np.stack([t[:3, :3] for t in training])
    ).mean()
    position_errors = [
        float(np.linalg.norm(t[:3, 3] - reference_position)) for t in fixed[-held_out:]
    ]
    angle_errors = [
        float(np.degrees(
            (reference_rotation.inv() * Rotation.from_matrix(t[:3, :3])).magnitude()
        ))
        for t in fixed[-held_out:]
    ]
    return {
        "held_out_count": held_out,
        "position_errors_mm": position_errors,
        "rotation_errors_deg": angle_errors,
        "max_position_error_mm": max(position_errors),
        "max_rotation_error_deg": max(angle_errors),
    }


def board_parameters(args):
    return {
        "squares_x": args.squares_x,
        "squares_y": args.squares_y,
        "square_mm": args.square_mm,
        "marker_mm": args.marker_mm,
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
    image = board.generateImage((round(width_mm * 10), round(height_mm * 10)))
    destination = Path(args.output)
    destination.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(destination / "charuco.png"), image)
    pdf = canvas.Canvas(str(destination / "charuco.pdf"), pagesize=landscape(A4))
    page_width, page_height = landscape(A4)
    if width_mm * mm > page_width - 20 * mm or height_mm * mm > page_height - 30 * mm:
        raise ValueError("Board is too large for landscape A4; use a larger paper layout.")
    pdf.drawImage(
        ImageReader(Image.fromarray(image)),
        (page_width - width_mm * mm) / 2,
        (page_height - height_mm * mm) / 2,
        width=width_mm * mm,
        height=height_mm * mm,
    )
    pdf.setFont("Helvetica", 9)
    pdf.drawString(
        15 * mm, page_height - 12 * mm,
        f"ChArUco {args.squares_x}x{args.squares_y}; square {args.square_mm:g} mm; "
        f"marker {args.marker_mm:g} mm; {args.dictionary}; print at 100%",
    )
    x, y = 30 * mm, 15 * mm
    pdf.line(x, y, x + 100 * mm, y)
    for end in (x, x + 100 * mm):
        pdf.line(end, y - 2 * mm, end, y + 2 * mm)
    pdf.drawString(x, y + 3 * mm, "100 mm")
    pdf.save()
    (destination / "board.json").write_text(
        json.dumps(board_parameters(args), indent=2) + "\n", encoding="utf-8"
    )
    print(f"Print at actual size: {destination / 'charuco.pdf'}")
    print(f"Pattern area: {width_mm:g} x {height_mm:g} mm")


def read_base_flange(cps):
    def read(function, *args):
        values = []
        code = function(*args, values)
        if code:
            raise RuntimeError(f"{function.__name__}: robot error {code}")
        return [float(value) for value in values]

    joints = read(cps.HRIF_ReadActJointPos, 0, 0)
    pose = read(cps.HRIF_GetForwardKin, 0, 0, joints, [0.0] * 6, [0.0] * 6)
    w, x, y, z = read(cps.HRIF_RPY2Quaternion, 0, *pose[3:6])
    return transform(Rotation.from_quat([x, y, z, w]).as_matrix(), pose[:3])


def estimate_board(rs, intrinsics, board, detector, image):
    corners, ids, _, _ = detector.detectBoard(image)
    if ids is None or len(ids) < 6 or board.checkCharucoCornersCollinear(ids):
        return None
    object_points, image_points = board.matchImagePoints(corners, ids)
    object_points = object_points.reshape(-1, 3).astype(np.float64)
    image_points = image_points.reshape(-1, 2).astype(np.float64)
    camera_matrix = np.array([
        [intrinsics.fx, 0, intrinsics.ppx],
        [0, intrinsics.fy, intrinsics.ppy],
        [0, 0, 1],
    ])
    ok, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix, None)
    if not ok:
        return None

    # Refine using RealSense's actual projection model, rather than assuming its
    # distortion coefficients always have OpenCV's Brown-Conrady interpretation.
    def residual(pose):
        rotation = cv2.Rodrigues(pose[:3])[0]
        camera_points = object_points @ rotation.T + pose[3:]
        projected = np.asarray([
            rs.rs2_project_point_to_pixel(intrinsics, (p / 1000.0).tolist())
            for p in camera_points
        ])
        return (projected - image_points).ravel()

    def jacobian(pose):
        baseline = residual(pose)
        columns = []
        for index, step in enumerate([1e-5] * 3 + [0.02] * 3):
            offset = np.zeros(6)
            offset[index] = step
            columns.append((residual(pose + offset) - baseline) / step)
        return np.column_stack(columns)

    fit = least_squares(
        residual, np.r_[rvec.ravel(), tvec.ravel()],
        jac=jacobian, max_nfev=100, x_scale="jac",
    )
    pose = transform(cv2.Rodrigues(fit.x[:3])[0], fit.x[3:])
    rms = float(np.sqrt(np.mean(np.sum(fit.fun.reshape(-1, 2) ** 2, axis=1))))
    return pose, rms, corners, ids


def collect(args):
    import pyrealsense2 as rs
    from dragonclaw.robot.CPS import CPSClient

    board = make_board(args)
    detector = cv2.aruco.CharucoDetector(board)
    cps = CPSClient()
    code = cps.HRIF_Connect(0, args.robot_ip, args.robot_port)
    if code:
        raise RuntimeError(f"HRIF_Connect: robot error {code}")
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(args.serial)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    profile = pipeline.start(config)
    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    run_name = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S")
    directory = Path(args.data_dir) / args.mode / run_name
    directory.mkdir(parents=True)
    metadata = {
        "mode": args.mode, "serial": args.serial, "board": board_parameters(args),
        "width": intr.width, "height": intr.height,
        "K": [[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]],
        "distortion_model": str(intr.model), "coeffs": list(intr.coeffs),
        "translation_unit": "mm", "camera_frame": "color_optical",
    }
    (directory / "camera.json").write_text(json.dumps(metadata, indent=2) + "\n")
    samples = []
    extrinsic = None
    print("SPACE: save stopped pose | S: solve (last 5 held out) | V: corner 0 in base | ESC: exit")
    print(f"Session: {directory}")
    try:
        while True:
            frame = pipeline.wait_for_frames().get_color_frame()
            image = np.asanyarray(frame.get_data()).copy()
            estimate = estimate_board(rs, intr, board, detector, image)
            view = image.copy()
            if estimate is not None:
                camera_board, rms, corners, ids = estimate
                cv2.aruco.drawDetectedCornersCharuco(view, corners, ids)
                point = camera_board @ np.r_[board.getChessboardCorners()[0], 1.0]
                pixel = rs.rs2_project_point_to_pixel(intr, (point[:3] / 1000.0).tolist())
                cv2.circle(view, tuple(np.rint(pixel).astype(int)), 9, (255, 0, 0), 2)
                label = f"samples={len(samples)} reprojection={rms:.2f}px"
            else:
                label = f"samples={len(samples)} show at least 6 non-collinear corners"
            cv2.putText(view, label, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 255), 1)
            cv2.imshow("ChArUco calibration", view)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                break
            if key == 32 and estimate is not None:
                base_flange = read_base_flange(cps)
                filename = f"{len(samples):03d}.png"
                cv2.imwrite(str(directory / filename), image)
                samples.append({
                    "image": filename, "frame_timestamp_ms": float(frame.get_timestamp()),
                    "T_base_flange": base_flange.tolist(),
                    "T_camera_board": camera_board.tolist(), "reprojection_rms_px": rms,
                })
                (directory / "samples.json").write_text(json.dumps(samples, indent=2) + "\n")
                print(f"Saved {len(samples)}: {filename}")
            if key in (ord("s"), ord("S")):
                if len(samples) < 8:
                    print("Need at least 8 poses (3 solve + 5 check); collect 25 as documented.")
                    continue
                robot = [np.array(s["T_base_flange"]) for s in samples]
                target = [np.array(s["T_camera_board"]) for s in samples]
                extrinsic = solve_handeye(args.mode, robot[:-5], target[:-5])
                report = validation_report(args.mode, robot, target, extrinsic)
                output = Path(args.output)
                output.parent.mkdir(parents=True, exist_ok=True)
                calibration = yaml.safe_load(output.read_text()) if output.exists() else {}
                calibration = calibration or {}
                name = "T_base_global" if args.mode == "global" else "T_flange_wrist"
                calibration[args.mode] = {
                    **metadata, name: extrinsic.tolist(), "training_count": len(samples) - 5,
                    "validation": report, "data_directory": str(directory),
                }
                output.write_text(yaml.safe_dump(calibration, sort_keys=False, allow_unicode=True))
                print(name, "\n", extrinsic)
                print("Held-out validation:", json.dumps(report))
                print(f"Saved: {output}")
            if key in (ord("v"), ord("V")) and estimate is not None:
                if extrinsic is None:
                    print("Press S to solve before checking a point.")
                    continue
                base_camera = (
                    extrinsic if args.mode == "global"
                    else read_base_flange(cps) @ extrinsic
                )
                point_base = base_camera @ camera_board @ np.r_[board.getChessboardCorners()[0], 1.]
                print("Blue circle: ChArUco corner 0, base XYZ (mm):", point_base[:3].tolist())
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()
        cps.HRIF_DisConnect(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    for mode in ("board", "wrist", "global"):
        command = commands.add_parser(mode)
        command.add_argument("--squares-x", type=int, default=7)
        command.add_argument("--squares-y", type=int, default=5)
        command.add_argument("--square-mm", type=float, default=30.)
        command.add_argument("--marker-mm", type=float, default=22.)
        command.add_argument("--dictionary", default="DICT_4X4_50")
        if mode == "board":
            command.add_argument("--output", default="data/calibration/board")
        else:
            command.add_argument("--serial", required=True)
            command.add_argument("--robot-ip", required=True)
            command.add_argument("--robot-port", type=int, default=10003)
            command.add_argument("--data-dir", default="data/calibration")
            command.add_argument("--output", default="configs/calib.yaml")
    args = parser.parse_args()
    generate_board(args) if args.mode == "board" else collect(args)


if __name__ == "__main__":
    main()

