"""用彩色轮廓和登记的桌面定位平放器械。"""

import json
from urllib.parse import quote

import numpy as np
from PIL import Image, ImageDraw

from .observe import observe
from .silhouette import silhouette
from .table import project_to_plane, read_table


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


def save_location(obs, result, outline):
    directory = obs["scene"].parent
    path = directory / "locations.json"
    records = json.loads(path.read_text()) if path.exists() else {}
    records[result["object_id"]] = result
    path.write_text(json.dumps(records, indent=2, ensure_ascii=False, allow_nan=False))

    rgb = obs["rgb"].copy()
    u, v = outline.T
    rgb[v, u] = rgb[v, u] * 0.6 + [0, 75, 100]
    image = Image.fromarray(rgb)
    draw = ImageDraw.Draw(image)
    x1, y1, x2, y2 = result["bbox"]
    draw.rectangle((x1, y1, x2-1, y2-1), outline="yellow", width=2)
    x, y = result["pixel"]
    draw.ellipse((x-4, y-4, x+4, y+4), fill="yellow", outline="white")
    image.save(directory / "located.png")


def locate_points(object_id, *, view="wrist", observation=None, bbox=None, detections=None,
                  table=None):
    """定位和抓取共用同一张彩色图、同一组轮廓像素。"""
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
    mask = detection.get("mask")
    outline = silhouette(obs["rgb"], box, mask)
    if len(outline) < 6:
        raise ValueError("器械轮廓不清晰，请贴着器械重新框选或传入模块 A 掩码")
    if table is None:
        table = detection.get("table_plane")
    plane = read_table() if table is None else np.asarray(table, dtype=float)
    xy = project_to_plane(obs, outline, plane)[:, :2]
    center, yaw, length, width = geometry(xy)
    pixel = outline[np.argmin(np.linalg.norm(xy - center, axis=1))]
    probs = detection.get("class_probs")
    if isinstance(probs, dict):
        probs = {str(k): float(v) for k, v in probs.items()}
    elif probs is not None:
        probs = np.asarray(probs).tolist()
    result = {
        "object_id": object_id, "view": obs["view"], "serial": obs["serial"],
        "host_time_ns": obs["host_time_ns"], "bbox": box,
        "class_probs": probs, "source": "rgb_plane", "table_plane": plane.tolist(),
        "center_xy_mm": center.round(3).tolist(), "pixel": pixel.tolist(),
        "table_z_mm": round(float(center @ plane[:2] + plane[2]), 3),
        "yaw_deg": yaw, "length_mm": length, "width_mm": width,
        "base_xyz_mm": None, "height_mm": None,
    }
    if detection.get("class_id") is not None:
        result["class_id"] = str(detection["class_id"])
    if "scene" in obs:
        if mask is not None:
            name = f"mask_{quote(object_id, safe='')}.png"
            Image.fromarray(np.asarray(mask, dtype=bool)).save(obs["scene"].parent / name)
            result["mask_file"] = name
        save_location(obs, result, outline)
        result["scene"] = str(obs["scene"])
    return obs, result, outline, mask


def locate(object_id, *, view="wrist", observation=None, bbox=None, detections=None,
           table=None):
    """直接调用时在 Mac 画框。模块 A 的检测结果按 object_id 索引，配合同一帧 observation 使用。"""
    return locate_points(object_id, view=view, observation=observation, bbox=bbox, detections=detections,
                         table=table)[1]
