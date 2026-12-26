"""在一帧 RGB-D 中定位平放的器械，输出 Base 下的表面位置与长轴方向。"""

import json
from urllib.parse import quote

import cv2
import numpy as np
from PIL import Image, ImageDraw

from .observe import observe


def color_rays(K, coeffs, distortion_model, uv):
    """从彩色像素得到相机坐标系下 Z=1 的射线。"""
    rays = np.ones((len(uv), 3))
    rays[:, :2] = (uv - K[:2, 2]) / K.diagonal()[:2]
    if np.any(coeffs):
        # 与手眼标定所用的 RealSense 反投影一致。
        inverse = distortion_model.endswith("inverse_brown_conrady")
        k1, k2, p1, p2, k3 = coeffs
        a, b = rays[:, :2].T
        x, y = a, b
        for _ in range(5):
            r2 = x*x + y*y
            f = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
            if inverse:
                x, y = x*f, y*f
            dx = 2*p1*x*y + p2*(r2 + 2*x*x)
            dy = 2*p2*x*y + p1*(r2 + 2*y*y)
            x, y = (a - dx) / f, (b - dy) / f
        rays[:, 0], rays[:, 1] = x, y
    return rays


def points_in_base(obs, uv, depth_m):
    """彩色像素及对应的 Z16 深度（米）转为 Base 三维点（毫米）。"""
    rays = color_rays(obs["color_K"], obs["color_coeffs"], obs["color_distortion_model"], uv)

    # rs.align 改了像素位置，深度值仍沿原深度相机的 Z 轴。
    cd = obs["T_color_depth"]
    z_axis = cd[:3, 2]
    z_color = (depth_m + cd[:3, 3] @ z_axis) / (rays @ z_axis)
    base = obs["T_base_color"]
    return ((rays * z_color[:, None]) @ base[:3, :3].T + base[:3, 3]) * 1000


def fit_plane(xyz, ring):
    """在指定区域拟合桌面 z=ax+by+c，返回平面参数和深度噪声阈值。"""
    xy1 = np.column_stack((xyz[:, :2], np.ones(len(xyz))))
    z = xyz[:, 2]
    if ring.sum() < 12:
        raise ValueError("没有足够的桌面深度，请让画面带上平整桌面")
    plane = [0, 0, np.median(z[ring])]
    for _ in range(4):
        residual = z - xy1 @ plane
        noise = 1.4826 * np.median(np.abs(residual[ring]))
        keep = ring & (np.abs(residual) <= max(1.5, 3 * noise))
        plane, _, rank, _ = np.linalg.lstsq(xy1[keep], z[keep], rcond=None)
        if rank < 3:
            raise ValueError("有效深度点无法确定桌面平面，请重新框选")
    return plane, max(1.5, 3 * noise)


def table_height(xyz, ring):
    plane, threshold = fit_plane(xyz, ring)
    return xyz[:, 2] - (xyz[:, :2] @ plane[:2] + plane[2]), threshold


def instrument_points(obs, bbox, mask=None):
    """保留框内高于桌面且相连的点，避免把斜放器械周围的桌面算进去。"""
    depth = obs["aligned_depth_m"]
    x1, y1, x2, y2 = bbox
    pad = 16
    left, top = max(0, x1-pad), max(0, y1-pad)
    crop = depth[top:y2+pad, left:x2+pad]
    v, u = np.nonzero(np.isfinite(crop) & (crop > 0))
    uv = np.column_stack((u + left, v + top))
    inside = (uv[:, 0] >= x1) & (uv[:, 0] < x2) & (uv[:, 1] >= y1) & (uv[:, 1] < y2)
    if not inside.any():
        raise ValueError("框内没有有效深度，请换个观察角度或拉开拍摄距离")
    xyz = points_in_base(obs, uv, crop[v, u])
    height, threshold = table_height(xyz, ~inside)
    foreground = inside & (height > threshold)
    if mask is not None:
        foreground &= np.asarray(mask, dtype=bool)[uv[:, 1], uv[:, 0]]

    # 剔除孤立的深度尖峰，同时保留只有一两个像素宽的细杆。
    row, col = v[foreground], u[foreground]
    surface = np.full(crop.shape, np.nan, dtype=np.float32)
    surface[row, col] = height[foreground]
    patches = np.lib.stride_tricks.sliding_window_view(np.pad(surface, 1, constant_values=np.nan), (3, 3))
    dz = np.abs(patches[row, col] - height[foreground, None, None])
    foreground[foreground] = np.count_nonzero(dz <= 2 * threshold, axis=(1, 2)) >= 2

    # 补合小孔只用于判断连通性，计算坐标始终使用实测点。
    image = np.zeros(crop.shape, np.uint8)
    image[v, u] = foreground
    filled = cv2.morphologyEx(image, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    count, labels = cv2.connectedComponents(filled)
    ids = labels[v, u]
    sizes = np.bincount(ids[foreground], minlength=count)
    sizes[0] = 0
    if sizes.max() < 6:
        raise ValueError("深度图中无法把器械与桌面分开，请换个视角重拍")
    # 金属反光会让一根细杆断成几段。按最大连通区域的长轴找回同轴片段。
    main = foreground & (ids == sizes.argmax())
    values, axes = np.linalg.eigh(np.cov(xyz[main, :2].T))
    keep = main
    if values[1] > 2 * values[0]:
        side = xyz[:, :2] @ axes[:, 0]
        lo, hi = np.percentile(side[main], [1, 99])
        inline = foreground & (side >= lo - 2) & (side <= hi + 2)
        hits = np.bincount(ids[inline], minlength=count)
        keep = foreground & (sizes[ids] >= 3) & (hits[ids] >= 0.5 * sizes[ids])
    return uv[keep], xyz[keep], height[keep]


def measure(uv, xyz, height):
    """用 Base XY 平面上的主轴求方向，取长轴中段附近可见表面的位置。"""
    xy = xyz[:, :2]
    values, axes = np.linalg.eigh(np.cov(xy.T))
    major, minor = axes[:, 1], axes[:, 0]
    along, across = xy @ major, xy @ minor
    low, high = np.percentile([along, across], [1, 99], axis=1)
    length, width = high - low
    center = np.column_stack((major, minor)) @ ((low + high) / 2)
    dist = np.linalg.norm(xy - center, axis=1)
    near = dist <= dist.min() + 3
    z = np.median(xyz[near, 2])
    index = np.argmin(np.hypot(dist, xyz[:, 2] - z))
    local = np.max(np.abs(uv - uv[index]), axis=1) <= 2
    local_z = xyz[local, 2]
    scatter = np.median(np.abs(local_z - np.median(local_z)))
    yaw = round(float(np.degrees(np.arctan2(major[1], major[0])) % 180), 2) % 180
    return {
        "base_xyz_mm": xyz[index].round(3).tolist(), "pixel": uv[index].tolist(),
        "center_xy_mm": center.round(3).tolist(), "center_offset_mm": round(float(dist[index]), 2),
        "yaw_deg": yaw if values[1] > 2 * values[0] else None,
        "length_mm": round(float(length), 2), "width_mm": round(float(width), 2),
        "height_mm": round(float(height[index]), 2),
        "point_count": len(xyz), "local_z_mad_mm": round(float(scatter), 3),
    }


def save_location(obs, result, uv):
    directory = obs["scene"].parent
    path = directory / "locations.json"
    records = json.loads(path.read_text()) if path.exists() else {}
    records[result["object_id"]] = result
    path.write_text(json.dumps(records, indent=2, ensure_ascii=False, allow_nan=False))

    rgb = obs["rgb"].copy()
    u, v = uv.T
    rgb[v, u] = rgb[v, u] * 0.5 + [0, 127, 0]
    image = Image.fromarray(rgb)
    draw = ImageDraw.Draw(image)
    x1, y1, x2, y2 = result["bbox"]
    draw.rectangle((x1, y1, x2-1, y2-1), outline="yellow", width=2)
    x, y = result["pixel"]
    draw.ellipse((x-4, y-4, x+4, y+4), fill="red", outline="white")
    image.save(directory / "located.png")


def locate_points(object_id, *, view="wrist", observation=None, bbox=None, detections=None):
    """定位和抓取共用同一次拍摄、分割及桌面拟合。"""
    object_id = str(object_id)
    obs = observation
    if detections is not None and obs is None:
        raise ValueError("请传入生成检测框时的 observation")
    if obs is None:
        obs = observe(view, select_bbox=bbox is None)
    detection = {}
    if detections is not None:
        if object_id not in detections:
            raise ValueError(f"本帧未检测到 {object_id}")
        detection = detections[object_id]
        bbox = detection["bbox"]
    elif bbox is None:
        bbox = obs.get("bbox")
        if "scene" in obs:
            path = obs["scene"].with_name("locations.json")
            if path.exists():
                records = json.loads(path.read_text())
                if object_id not in records:
                    raise ValueError(f"这次拍摄没有 {object_id} 的定位记录，请指定 --bbox")
                detection = records[object_id]
                bbox = detection["bbox"]
                if "mask_file" in detection:
                    detection["mask"] = np.asarray(Image.open(path.parent / detection["mask_file"]))
    if bbox is None:
        raise ValueError("这次拍摄未画框，请指定 --bbox X1 Y1 X2 Y2")
    h, w = obs["aligned_depth_m"].shape
    x1, y1 = np.floor(bbox[:2]).astype(int)
    x2, y2 = np.ceil(bbox[2:]).astype(int)
    box = [max(0, int(x1)), max(0, int(y1)), min(w, int(x2)), min(h, int(y2))]
    uv, xyz, height = instrument_points(obs, box, detection.get("mask"))
    probs = detection.get("class_probs")
    if isinstance(probs, dict):
        probs = {str(k): float(v) for k, v in probs.items()}
    elif probs is not None:
        probs = np.asarray(probs).tolist()
    result = {
        "object_id": object_id, "view": obs["view"], "serial": obs["serial"],
        "host_time_ns": obs["host_time_ns"], "bbox": box,
        "class_probs": probs, **measure(uv, xyz, height),
    }
    if detection.get("class_id") is not None:
        result["class_id"] = str(detection["class_id"])
    if "scene" in obs:
        if detection.get("mask") is not None:
            name = f"mask_{quote(object_id, safe='')}.png"
            Image.fromarray(np.asarray(detection["mask"], dtype=bool)).save(obs["scene"].parent / name)
            result["mask_file"] = name
        save_location(obs, result, uv)
        result["scene"] = str(obs["scene"])
    return obs, result, (uv, xyz, height)


def locate(object_id, *, view="wrist", observation=None, bbox=None, detections=None):
    """直接调用时在 Mac 画框。模块 A 的检测结果按 object_id 索引，配合同一帧 observation 使用。"""
    return locate_points(object_id, view=view, observation=observation, bbox=bbox, detections=detections)[1]
