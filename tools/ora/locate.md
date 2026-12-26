# Step 4.4 第二批　器械定位

## 1　拍摄并画框

按[第一批第 1、2 步](observe.md)启动 Mac 服务并登录服务器。把一件器械平放在桌上，画面里留出周围的桌面。

在服务器运行，机械臂保持原位。

```bash
../ora-runtime/ORA/.venv/bin/python -m dragonclaw.skills locate tool1
```

Mac 会弹出刚拍的彩色图。**拖框圈住整件器械，按回车确认**，按 C 取消。`tool1` 是你给这件实物起的编号，另一件可用 `tool2`。

## 2　看结果

打开终端打印的服务器目录。看 `located.png`，黄框是选择范围，绿色是参与定位的点，红点是选中的器械表面位置。先看红点是否落在器械上、绿色是否覆盖杆身。

| `locations.json` 字段 | 含义 |
|---|---|
| `base_xyz_mm` | 红点在机械臂基座下的 X、Y、Z，单位 mm。[抓取技能](grasp.md)会结合杆身宽度和桌面高度另算夹持中心 |
| `yaw_deg` | 长轴在 Base XY 平面内从 +X 向 +Y 的角度，范围 0° 到 180°，首尾等价。方向不明显时为空 |
| `length_mm`、`width_mm`、`height_mm` | 可见部分的长和宽、红点高出桌面的距离 |
| `center_offset_mm` | 红点到可见轮廓中心的水平距离。中心缺深度时会选附近的实测点 |
| `local_z_mad_mm` | 红点周围的高度波动。实际定位误差要用针尖测量 |

同一次拍摄中，每件器械的结果按编号保存在 `locations.json`。`located.png` 显示最近一次定位。

## 3　复用已有照片

在服务器把 `wrist_时间戳` 换成实际目录名，四个数字换成 `rgb.png` 上的左上角和右下角像素坐标，右下角不含在框内。此命令直接读取原图、深度和当时的相机位姿。

```bash
../ora-runtime/ORA/.venv/bin/python -m dragonclaw.skills locate tool2 \
  --scene data/observations/wrist_时间戳 --bbox 120 100 450 310
```

## 模块 A 接口

用同一帧图像做识别和定位。将检测结果按实例编号组织，`bbox` 使用彩色图像素坐标，`class_probs` 保留识别概率。有分割结果时可加与彩色图同尺寸的布尔数组 `mask`。

```python
from dragonclaw.skills import locate, observe

obs = observe("wrist")
# bbox 和 class_probs 来自模块 A 对 obs["rgb"] 的识别结果
detections = {"tool1": {"bbox": bbox, "class_probs": class_probs}}
target = locate("tool1", observation=obs, detections=detections)
print(target["base_xyz_mm"], target["yaw_deg"])
```
