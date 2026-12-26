"""按实测深度分开器械与周围障碍物。"""

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt

from .table import points_in_base
from ..robot.contact import above_table


def contact_pixels(obs, box, outline, plane, *, mask=None):
    """返回属于器械的实测深度像素 (u, v)，只用于接触和碰撞检查。"""
    x1, y1, x2, y2 = box
    depth = obs["aligned_depth_m"][y1:y2, x1:x2]
    v, u = np.nonzero((depth > 0) & (depth < 2.5))
    xyz = points_in_base(obs, np.column_stack((u + x1, v + y1)), depth[v, u])
    above = np.zeros(depth.shape, bool)
    above[v, u] = above_table(xyz, plane)
    seed = np.zeros_like(above)
    seed[outline[:, 1] - y1, outline[:, 0] - x1] = True
    seed &= above

    # 640×480 下只补轮廓边缘 4 px 内、深度差不超过 3 mm 的点。
    if mask is None and seed.any():
        distance, nearest = distance_transform_edt(~seed, return_indices=True)
        mm = np.rint(depth * 1000)
        above &= (distance <= 4) & (np.abs(mm - mm[tuple(nearest)]) <= 3)
    elif mask is not None:
        above &= np.asarray(mask, bool)[y1:y2, x1:x2]
        seed &= above
    else:
        return np.empty((0, 2), dtype=int)

    # 保留与轮廓内至少两个实测点连通的区域，避免跨过空洞吞入邻物。
    count, labels = cv2.connectedComponents(above.astype(np.uint8), connectivity=4)
    hits = np.bincount(labels[seed], minlength=count)
    v, u = np.nonzero(hits[labels] >= 2)
    return np.column_stack((u + x1, v + y1))
