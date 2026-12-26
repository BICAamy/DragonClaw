"""从彩色图提取器械轮廓内的像素，供平面投影和长轴估计使用。"""

import cv2
import numpy as np


def silhouette(rgb, bbox, mask=None):
    """返回框内器械的全图 (u, v) 像素，优先采用模块 A 的全图掩码。"""
    x1, y1, x2, y2 = bbox
    empty = np.empty((0, 2), dtype=int)
    if x2 <= x1 or y2 <= y1:
        return empty
    if mask is not None:
        v, u = np.nonzero(np.asarray(mask)[y1:y2, x1:x2])
        return np.column_stack((u + x1, v + y1))

    # 从框外一圈估计桌面亮度，兼容深色和浅色背景。
    left, top = max(0, x1 - 4), max(0, y1 - 4)
    gray = cv2.cvtColor(rgb[top:y2 + 4, left:x2 + 4], cv2.COLOR_RGB2GRAY)
    roi = np.s_[y1 - top:y2 - top, x1 - left:x2 - left]
    ring = np.ones(gray.shape, bool)
    ring[roi] = False
    crop = gray[roi]
    if np.ptp(crop) < 15:
        return empty
    background = np.median(gray[ring] if ring.any() else crop)
    split, binary = cv2.threshold(crop, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    if background > split:
        binary = cv2.bitwise_not(binary)

    def component(binary):
        # 合上杆身反光造成的窄缺口，主体应覆盖手框的大部分长度。
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        closed = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        _, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
        if len(stats) < 2:
            return empty
        main = 1 + stats[1:, cv2.CC_STAT_AREA].argmax()
        _, _, width, height, area = stats[main]
        if area < 12 or max(width, height) < 0.6 * max(crop.shape):
            return empty
        v, u = np.nonzero(labels == main)
        if abs(np.median(crop[v, u]) - background) < 15:
            return empty
        return np.column_stack((u + x1, v + y1))

    outline = component(binary)
    if len(outline):
        return outline

    # 反光带或阴影主导阈值时，只看桌面亮度另一侧的对比。
    if background > split:
        contrast = np.maximum(crop, int(background))
        mode = cv2.THRESH_BINARY
    else:
        contrast = np.minimum(crop, int(background))
        mode = cv2.THRESH_BINARY_INV
    return component(cv2.threshold(contrast, 0, 255, mode | cv2.THRESH_OTSU)[1])
