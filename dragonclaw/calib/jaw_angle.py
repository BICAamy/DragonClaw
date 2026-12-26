"""从腕部相机拍摄的全开、全闭两张原图测量夹爪开合轴方向。"""

import argparse
from contextlib import closing

import cv2
import numpy as np

from ..robot.e05 import E05
from ..robot.motion_scene import CameraPool
from ..skills.locate import color_rays


def jaw_angle(wrist, opened, closed):
    """开合轴在法兰 XY 平面内从 +X 朝 +Y 的角度，单位为度。"""
    uv = np.array([opened, closed], dtype=float)
    rays = color_rays(np.asarray(wrist["K"]), wrist["coeffs"], wrist["distortion_model"], uv)
    rays = rays @ np.asarray(wrist["T_flange_wrist"])[:3, :3].T
    # 平行指上的标记只沿法兰 XY 移动。两条射线按同一 Z 归一化，未知高度只影响长度。
    a, b = rays[:, :2] / rays[:, 2:3]
    dx, dy = a - b
    if dx == dy == 0:
        raise ValueError("两次点击重合，无法确定开合方向")
    return round(float(np.degrees(np.arctan2(dy, dx))) % 180, 2) % 180


def click_mark(title, image=None, pipeline=None):
    point = None

    def click(event, x, y, flags, param):
        nonlocal point
        if event == cv2.EVENT_LBUTTONDOWN:
            point = (np.array([x, y]) + 0.5) / 2 - 0.5

    cv2.namedWindow(title)
    cv2.setMouseCallback(title, click)
    while point is None:
        if pipeline:
            frame = pipeline.wait_for_frames(10000).get_color_frame()
            image = cv2.cvtColor(np.asanyarray(frame.get_data()), cv2.COLOR_RGB2BGR)
        cv2.imshow(title, cv2.resize(image, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC))
        if cv2.waitKey(20) == 27 or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
            raise SystemExit
    cv2.destroyWindow(title)
    return point


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--images", nargs=2, metavar=("OPEN", "CLOSED"), help="用已有的全开和全闭原图")
    args = parser.parse_args()
    calib = E05().calib
    wrist = calib["wrist"]
    print("先全开，后全闭。请依次左键点击同一指尖侧面的同一标记中心，Esc 退出。")
    titles = ("1/2 Open", "2/2 Closed")
    if args.images:
        images = [cv2.imread(path) for path in args.images]
        if any(im is None or im.shape[:2] != (wrist["height"], wrist["width"]) for im in images):
            parser.error(f"请使用腕部相机的 {wrist['width']}×{wrist['height']} 原图")
        opened, closed = [click_mark(title, im) for title, im in zip(titles, images)]
    else:
        with closing(CameraPool(calib)) as cameras:
            _, pipeline, _ = cameras.stream("wrist")
            opened, closed = [click_mark(title, pipeline=pipeline) for title in titles]
    angle = jaw_angle(wrist, opened, closed)
    print("请手动更新 configs/e05_pro.yaml 的 gripper 配置")
    print(f"  jaw_angle_deg: {angle:.2f}")


if __name__ == "__main__":
    main()
