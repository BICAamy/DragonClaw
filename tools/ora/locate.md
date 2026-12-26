# Step 4.4 第二批　器械定位

按[观察与通信](observe.md)启动 Mac 服务并登录服务器。以下命令都在服务器项目根目录运行，机械臂保持原位。

## 1　拍摄并画框

把一件器械平放在桌上，周围留出空白桌面。

```bash
py=../ora-runtime/ORA/.venv/bin/python
"$py" -m dragonclaw.skills locate tool1
```

在 Mac 彩色图里贴着整件器械画框，按回车。程序用彩色轮廓找回断开的杆身，深度点足够时直接测量三维位置。深度只剩局部时，用轮廓估计长轴。

## 2　近拍看不到桌面深度时，登记一次桌面

把腕部标定用的 **7×5 ChArUco 纸板（格长 20 mm）** 平铺在器械所在的台面，画面里看清整块板。纸下不要垫文件夹，否则记录的是文件夹顶面的高度。

```bash
"$py" -m dragonclaw.skills table
```

看到“已登记桌面”后拿走板，放上器械。腕部相机可以随机械臂换视角。桌面与机械臂底座的相对位置变化后重新登记。

```bash
"$py" -m dragonclaw.skills locate tool1 --table
```

`--table` 读取 `data/ora/e05_pro/table.json`。想单独看彩色图的定位效果，再加 `--rgb-only`。同一画面可加 `--scene data/observations/wrist_时间戳` 复用照片与画框。

## 3　看结果

`located.png` 中，蓝色是彩色轮廓，绿色是实测点，红点是选中的实测表面点。没有实测点时用黄点标出轮廓中部。

| `locations.json` 的 `source` | 能读出什么 |
|---|---|
| `depth` | Base 实测表面点 `base_xyz_mm`、长轴方向和可见长宽 |
| `rgb_depth` | 局部实测表面点。中心、长轴和长宽由彩色轮廓投影到桌面估计 |
| `rgb_plane` | 只有桌面投影，`center_xy_mm` 是估计中心，表面 XYZ 和高度为空 |
| `rgb` | 只有图像像素和方向，登记桌面后加 `--table` 可估计 Base XY |

`yaw_deg` 是 Base 平面内从 +X 向 +Y 的长轴角度，首尾相差 180° 等价。`image_yaw_deg` 是图像中从向右往下量的角度。长轴不明显时角度为空。

桌面投影适合平放的薄器械。方头越高、相机越斜，投影偏差越大。[抓取](grasp.md)根据实测点另选夹持位置。

## 模块 A 接口

`bbox` 是彩色图左上角和右下角的像素坐标，右下角不含在框内。手动指定时加 `--bbox X1 Y1 X2 Y2`。模块 A 提供同尺寸的布尔掩码 `mask` 时优先用它，没有时从框内提取轮廓。

```python
from dragonclaw.skills import locate, observe, read_table

obs = observe("wrist")
# bbox、mask 和 class_probs 来自模块 A 对 obs["rgb"] 的识别结果
detections = {"tool1": {"bbox": bbox, "mask": mask, "class_probs": class_probs}}
target = locate("tool1", observation=obs, detections=detections, table=read_table())
print(target["source"], target["base_xyz_mm"], target["center_xy_mm"], target["yaw_deg"])
```
