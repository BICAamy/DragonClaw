# Step 4.4 第二批　器械定位

按[观察与通信](observe.md)启动 Mac 服务并登录服务器。以下命令在服务器项目根目录运行，机械臂保持原位。

## 1　登记桌面

把腕部标定用的 **7×5 ChArUco 标定纸（格长 20 mm）** 直接平铺在器械所在的台面上，让腕部相机看清整张纸。垫文件夹会把登记的桌面抬高。

```bash
py=../ora-runtime/ORA/.venv/bin/python
"$py" -m dragonclaw.skills table
```

看到“已登记桌面”后拿走纸。结果保存在 `data/ora/e05_pro/table.json`。换器械或移动机械臂可沿用这次登记。桌面和底座相对位置变化后重新登记。

## 2　拍摄并画框

把新器械 `tool2` 平放在桌上，周围留出空白。

```bash
"$py" -m dragonclaw.skills locate tool2
```

在 Mac 彩色图里贴着整件器械画框，按回车。服务器把 RGB 轮廓投影到已登记的桌面，计算位置、长轴方向和长宽。深度图留给避障和持物碰撞检查。

## 3　看结果

在终端打印的目录里打开 `located.png`。蓝色是器械轮廓，黄点是靠近轮廓中心的像素。`locations.json` 按器械编号保存结果。

| 字段 | 含义 |
|---|---|
| `center_xy_mm` | 轮廓中心在基座坐标系下的 X、Y，单位 mm |
| `table_z_mm` | 该位置的桌面高度，以机械臂基座为零点，单位 mm |
| `yaw_deg` | 长轴从 Base +X 向 +Y 的角度，首尾相差 180° 等价。长轴不明显时为空 |
| `length_mm`、`width_mm` | 整件器械投影到桌面的长、宽，单位 mm |

器械越高、视角越斜，投影偏差越大。[抓取](grasp.md)时单独提供夹持处的实测高度。

想复查同一张照片，把下方目录换成上次输出的目录。`--scene` 沿用原画框和当时登记的桌面，另加 `--table` 可改用当前登记的桌面。

```bash
"$py" -m dragonclaw.skills locate tool2 --scene data/observations/wrist_时间戳
```

## 模块 A 接口

`bbox` 是彩色图左上角和右下角的像素坐标，右下角不含在框内。手动指定时加 `--bbox X1 Y1 X2 Y2`。有与彩色图同尺寸的布尔掩码 `mask` 时优先用它，没有时从框内提取轮廓。

```python
from dragonclaw.skills import locate, observe

obs = observe("wrist")
# bbox、mask 和 class_probs 来自模块 A 对 obs["rgb"] 的识别结果
detections = {"tool2": {"bbox": bbox, "mask": mask, "class_probs": class_probs}}
target = locate("tool2", observation=obs, detections=detections)
print(target["center_xy_mm"], target["yaw_deg"])
```
