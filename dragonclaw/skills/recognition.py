"""将随夹爪移动的器械投影到当前 RGB 图，用模块 A 的检测结果复核身份。"""

import numpy as np

from .locate import color_rays

CLASSES = tuple(f"{i:02d}" for i in range(1, 17))


def project_target(obs, target_tcp_mm):
    """将抓取时记录的器械表面点投到当前彩色相机，保留画面内的像素。"""
    camera = np.linalg.solve(obs["T_base_color"], obs["T_base_grasp"])
    points = np.asarray(target_tcp_mm).reshape(-1, 3)
    xyz = points @ camera[:3, :3].T + camera[:3, 3] * 1000
    xyz = xyz[xyz[:, 2] > 0]
    xy = xyz[:, :2] / xyz[:, 2:3]
    h, w = obs["rgb"].shape[:2]
    K, coeffs = np.asarray(obs["color_K"]), obs["color_coeffs"]
    focal = K.diagonal()[:2]
    uv = xy * focal + K[:2, 2]
    if np.any(coeffs):
        # 反求产生目标射线的彩色像素，与定位用相同的畸变模型。
        for _ in range(5):
            pixel = np.clip(uv, 0, [w - 1, h - 1])
            rays = color_rays(K, coeffs, obs["color_distortion_model"], pixel)
            uv = pixel + (xy - rays[:, :2]) * focal
    uv = np.rint(uv)
    return uv[np.all((uv >= 0) & (uv < [w, h]), axis=1)].astype(int)


def review(obs, target_tcp_mm, object_id, expected_class_id=None, recognizer=None):
    """识别器接收 RGB、序列号和时间戳，返回按实例编号组织的检测结果或匿名检测列表。"""
    expected = None if expected_class_id is None else str(expected_class_id).zfill(2)
    result = {
        "object_id": str(object_id), "expected_class_id": expected, "predicted_class_id": None,
        "class_probs": None, "bbox": None, "projected_bbox": None, "verification": "unavailable",
    }
    uv = project_target(obs, target_tcp_mm)
    if len(uv):
        result["projected_bbox"] = np.r_[uv.min(axis=0), uv.max(axis=0) + 1].tolist()
    if recognizer is None:
        return result
    if not len(uv):
        return {**result, "verification": "not_visible"}

    detections = recognizer(obs["rgb"], obs["serial"], obs["host_time_ns"])
    if isinstance(detections, dict):
        detections = [d for key, d in detections.items() if str(key) == str(object_id)]

    # 只接受覆盖过半可见投影点的框，排除恰好落在器械中心的小目标。
    matches = []
    for detection in detections:
        lo, hi = np.asarray(detection["bbox"]).reshape(2, 2)
        inside = np.all((lo <= uv) & (uv < hi), axis=1)
        if np.count_nonzero(inside) > len(uv) / 2:
            matches.append(detection)
    if not matches:
        return {**result, "verification": "not_found"}
    result["verification"] = "ambiguous"
    if len(matches) > 1:
        return result

    detection = matches[0]
    result["bbox"] = np.asarray(detection["bbox"]).tolist()
    probs = detection.get("class_probs")
    if probs is None:
        return result
    if isinstance(probs, dict):
        scores = {str(k).zfill(2): float(v) for k, v in probs.items()}
        if not scores.keys() <= set(CLASSES):
            raise ValueError("识别结果应使用 D1 类别编号 01～16")
        result["class_probs"] = scores
    else:
        values = np.asarray(probs, dtype=float)
        if values.shape != (len(CLASSES),):
            raise ValueError("类别概率数组应按 D1 编号 01～16 排列")
        result["class_probs"] = values.tolist()
        scores = dict(zip(CLASSES, values))
    if any(not 0 <= p <= 1 for p in scores.values()):
        raise ValueError("类别概率应为 0 到 1 之间的数值")
    top = max(scores.values(), default=0)
    winners = [k for k, p in scores.items() if p == top]
    if top <= 0 or len(winners) != 1:
        return result
    result["predicted_class_id"] = winners[0]
    result["verification"] = "identified"
    if expected is not None:
        result["verification"] = "matched" if winners[0] == expected else "mismatch"
    return result
