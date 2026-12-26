"""从彩色轮廓和可用的深度点定位平放器械。"""

import json
from urllib.parse import quote

import cv2
import numpy as np
from PIL import Image, ImageDraw

from .observe import observe
from .silhouette import silhouette
from .table import color_rays, project_to_plane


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
    indices = np.flatnonzero(ring)
    if len(indices) < 12:
        raise ValueError("没有足够的桌面深度，请让画面带上平整桌面")
    xyz = xyz[indices]
    xy1 = np.column_stack((xyz[:, :2], np.ones(len(xyz))))
    z = xyz[:, 2]
    plane = [0, 0, np.median(z)]
    for _ in range(4):
        residual = np.abs(z - xy1 @ plane)
        noise = 1.4826 * np.median(residual)
        keep = np.flatnonzero(residual <= max(1.5, 3 * noise))
        plane, _, rank, _ = np.linalg.lstsq(xy1[keep], z[keep], rcond=None)
        if rank < 3:
            raise ValueError("有效深度点无法确定桌面平面，请重新框选")
    return plane, max(1.5, 3 * noise)


def depth_target(obs, bbox, mask, outline, plane):
    """用实测点确定器械表面。桌面可由本帧框外深度拟合，也可以事先登记。"""
    depth = obs["aligned_depth_m"]
    x1, y1, x2, y2 = bbox
    pad = 16
    left, top = max(0, x1-pad), max(0, y1-pad)
    crop = depth[top:y2+pad, left:x2+pad]
    v, u = np.nonzero(np.isfinite(crop) & (crop > 0))
    if not len(u):
        return None, plane
    uv = np.column_stack((u + left, v + top))
    inside = (uv[:, 0] >= x1) & (uv[:, 0] < x2) & (uv[:, 1] >= y1) & (uv[:, 1] < y2)
    xyz = points_in_base(obs, uv, crop[v, u])
    registered = plane is not None
    if not registered:
        try:
            plane, threshold = fit_plane(xyz, ~inside)
        except ValueError:
            return None, None
    height = xyz[:, 2] - (xyz[:, :2] @ plane[:2] + plane[2])
    if registered:
        # 框外接近登记平面的实测点只用来估计噪声，缺失时仍可使用登记平面。
        ring = height[~inside & (np.abs(height) < 5)]
        threshold = max(1.5, np.percentile(ring, 95)) if len(ring) >= 12 else 1.5
    foreground = inside & (height > threshold)
    holes = ~np.isfinite(crop) | (crop == 0)
    region = np.zeros(crop.shape, bool)
    region[outline[:, 1] - top, outline[:, 0] - left] = True
    if mask is not None or (registered and len(outline)):
        foreground &= region[v, u]
        holes &= region

    # 剔除孤立的深度尖峰，同时保留只有一两个像素宽的细杆。
    row, col = v[foreground], u[foreground]
    surface = np.full(crop.shape, np.nan, dtype=np.float32)
    surface[row, col] = height[foreground]
    patches = np.lib.stride_tricks.sliding_window_view(np.pad(surface, 1, constant_values=np.nan), (3, 3))
    dz = np.abs(patches[row, col] - height[foreground, None, None])
    foreground[foreground] = np.count_nonzero(dz <= 2 * threshold, axis=(1, 2)) >= 2

    # 方头和细杆之间可能缺一段深度。先连接短缺口，再选主体，避免只留下方头。
    # 640×480 下最多跨 10 像素，只跨无深度区，实测桌面仍将不同物体隔开。
    image = np.zeros(crop.shape, np.uint8)
    image[v, u] = foreground
    closed = cv2.morphologyEx(image, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    image[holes] = closed[holes]
    count, labels = cv2.connectedComponents(image)
    ids = labels[v, u]
    sizes = np.bincount(ids[foreground], minlength=count)
    sizes[0] = 0
    if sizes.max() < 6:
        return None, plane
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
    # 杆身可能隔着大片深度空洞。只合并落在同一彩色轮廓内的实测片段。
    if len(outline):
        hits = np.bincount(ids[foreground & region[v, u]], minlength=count)
        matched = (sizes >= 3) & (hits > sizes / 2)
        if matched[sizes.argmax()]:
            keep |= foreground & matched[ids] & region[v, u]
    return (uv[keep], xyz[keep], height[keep]), plane


def geometry(xy):
    """长轴无首尾，方向按 180° 取模。"""
    values, axes = np.linalg.eigh(np.cov(xy.T))
    major = axes[:, 1]
    low, high = np.percentile(xy @ axes, [1, 99], axis=0)
    width, length = high - low
    center = axes @ ((low + high) / 2)
    yaw = None
    if values[1] > 2 * values[0]:
        yaw = round(float(np.degrees(np.arctan2(major[1], major[0])) % 180), 2) % 180
    return center, yaw, round(float(length), 2), round(float(width), 2)


def measure(uv, xyz, height, shape=None):
    """选取中心附近的实测表面点，保留该点的局部深度离散度。"""
    xy = xyz[:, :2]
    center, yaw, length, width = shape if shape is not None else geometry(xy)
    dist = np.linalg.norm(xy - center, axis=1)
    near = dist <= dist.min() + 3
    z = np.median(xyz[near, 2])
    index = np.argmin(np.hypot(dist, xyz[:, 2] - z))
    local = np.max(np.abs(uv - uv[index]), axis=1) <= 2
    local_z = xyz[local, 2]
    scatter = np.median(np.abs(local_z - np.median(local_z)))
    return {
        "base_xyz_mm": xyz[index].round(3).tolist(), "pixel": uv[index].tolist(),
        "center_xy_mm": center.round(3).tolist(), "center_offset_mm": round(float(dist[index]), 2),
        "yaw_deg": yaw, "length_mm": length, "width_mm": width,
        "height_mm": round(float(height[index]), 2),
        "point_count": len(xyz), "local_z_mad_mm": round(float(scatter), 3),
    }


def span(uv):
    """外接矩形的短边、长边，单位为像素。"""
    return np.sort(cv2.minAreaRect(uv.astype(np.float32))[1])


def localize(obs, box, mask, plane, rgb_only):
    outline = silhouette(obs["rgb"], box, mask)
    points = None
    if not rgb_only and "aligned_depth_m" in obs:
        points, plane = depth_target(obs, box, mask, outline, plane)

    # 有完整三维轮廓时保留实测几何，避免把高出桌面的方头压到桌面上。
    if points is not None:
        uv, xyz, _ = points
        shape = geometry(xyz[:, :2])
        if len(outline) >= 6:
            width, length = span(uv) / np.maximum(span(outline), 1)
            if shape[1] is None or length < 0.7 or width < 0.5:
                projected = geometry(project_to_plane(obs, outline, plane)[:, :2])
                if projected[1] is not None and (projected[2] > shape[2] or width < 0.5):
                    return {"source": "rgb_depth", **measure(*points, projected)}, points, outline
        return {"source": "depth", **measure(*points, shape)}, points, outline

    if len(outline) < 6:
        raise ValueError("器械轮廓不清晰，请贴着器械重新框选或传入模块 A 掩码")
    result = dict(base_xyz_mm=None, height_mm=None, point_count=0, center_offset_mm=None,
                  local_z_mad_mm=None, yaw_deg=None, center_xy_mm=None, length_mm=None, width_mm=None)
    if plane is None:
        xy = outline
        center, yaw, length, width = geometry(xy)
        result.update(source="rgb", image_yaw_deg=yaw, length_px=length, width_px=width)
    else:
        xy = project_to_plane(obs, outline, plane)[:, :2]
        center, yaw, length, width = geometry(xy)
        result.update(source="rgb_plane", center_xy_mm=center.round(3).tolist(),
                      yaw_deg=yaw, length_mm=length, width_mm=width)
    result["pixel"] = outline[np.argmin(np.linalg.norm(xy - center, axis=1))].tolist()
    return result, None, outline


def save_location(obs, result, points, outline):
    directory = obs["scene"].parent
    path = directory / "locations.json"
    records = json.loads(path.read_text()) if path.exists() else {}
    records[result["object_id"]] = result
    path.write_text(json.dumps(records, indent=2, ensure_ascii=False, allow_nan=False))

    rgb = obs["rgb"].copy()
    u, v = outline.T
    rgb[v, u] = rgb[v, u] * 0.6 + [0, 75, 100]
    if points is not None:
        u, v = points[0].T
        rgb[v, u] = rgb[v, u] * 0.5 + [0, 127, 0]
    image = Image.fromarray(rgb)
    draw = ImageDraw.Draw(image)
    x1, y1, x2, y2 = result["bbox"]
    draw.rectangle((x1, y1, x2-1, y2-1), outline="yellow", width=2)
    x, y = result["pixel"]
    draw.ellipse((x-4, y-4, x+4, y+4), fill="red" if points is not None else "yellow", outline="white")
    image.save(directory / "located.png")


def locate_points(object_id, *, view="wrist", observation=None, bbox=None, detections=None,
                  table=None, rgb_only=False):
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
    h, w = obs["rgb"].shape[:2]
    x1, y1 = np.floor(bbox[:2]).astype(int)
    x2, y2 = np.ceil(bbox[2:]).astype(int)
    box = [max(0, int(x1)), max(0, int(y1)), min(w, int(x2)), min(h, int(y2))]
    if box[0] >= box[2] or box[1] >= box[3]:
        raise ValueError("请在图像内框选器械")
    measured, points, outline = localize(obs, box, detection.get("mask"), table, rgb_only)
    probs = detection.get("class_probs")
    if isinstance(probs, dict):
        probs = {str(k): float(v) for k, v in probs.items()}
    elif probs is not None:
        probs = np.asarray(probs).tolist()
    result = {
        "object_id": object_id, "view": obs["view"], "serial": obs["serial"],
        "host_time_ns": obs["host_time_ns"], "bbox": box,
        "class_probs": probs, **measured,
    }
    if detection.get("class_id") is not None:
        result["class_id"] = str(detection["class_id"])
    if table is not None:
        result["table_plane"] = np.asarray(table).tolist()
    if "scene" in obs:
        if detection.get("mask") is not None:
            name = f"mask_{quote(object_id, safe='')}.png"
            Image.fromarray(np.asarray(detection["mask"], dtype=bool)).save(obs["scene"].parent / name)
            result["mask_file"] = name
        save_location(obs, result, points, outline)
        result["scene"] = str(obs["scene"])
    return obs, result, points


def locate(object_id, *, view="wrist", observation=None, bbox=None, detections=None,
           table=None, rgb_only=False):
    """直接调用时在 Mac 画框。模块 A 的检测结果按 object_id 索引，配合同一帧 observation 使用。"""
    return locate_points(object_id, view=view, observation=observation, bbox=bbox, detections=detections,
                         table=table, rgb_only=rgb_only)[1]
