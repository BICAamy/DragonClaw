# Step 4.4 第三批　抓取一件器械

## 1　核对夹爪开合方向

当前夹爪开合轴角度实测为 **22.93°**。夹爪相对法兰的安装方向没变，直接进入第 2 步。重新安装夹爪后，按下面的方法复测。

1. 先退出相机服务。在 Mac 的 `robot` 环境运行 `python -m dragonclaw.robot.gripper`，夹爪已初始化时输入 `open`。
2. 保持机械臂不动。另开一个 `robot` 终端，运行下面的命令。在相机画面中点击全开时一个指尖上容易辨认的角点。

   ```bash
   sudo "$(command -v python)" -m dragonclaw.calib.jaw_angle
   ```

3. 在夹爪终端输入 `close`，全闭后在第二个窗口点击同一个点。把输出填入 [e05_pro.yaml](../../configs/e05_pro.yaml) 的 `gripper.jaw_angle_deg`，同步到服务器。夹爪终端输入 `open`，再输入 `quit`。

## 2　量尺寸，先看规划

按[第二批](locate.md)登记桌面。把新器械 `tool2` 平放在台面上，选一段粗细均匀、贴着桌面的手柄，量两个尺寸。

- **H 高度**　从桌面到夹持段顶部的垂直距离，必填。程序用它修正斜视偏差、计算下降高度。
- **W 宽度**　沿夹爪开合方向量出的横宽，用来选取匹配的夹持段和计算开口。未提供宽度时由 RGB 估算。

夹爪初始化后保持空载。在服务器输入两个实测值，单位 mm，数字之间用空格隔开。只量了高度时，输入一个数字并省略后面命令的 `--width-mm "$W"`。

```bash
export CUDA_VISIBLE_DEVICES=0
py=../ora-runtime/ORA/.venv/bin/python
read -rp '夹持段高度 H 和宽度 W（mm） ' H W
"$py" -m dragonclaw.skills grasp tool2 --height-mm "$H" --width-mm "$W" --plan-only
```

在 Mac 框住整件器械，按回车。程序沿长轴找合适的夹持段，优先选中部。夹爪竖直向下，抓取点和它上方 60 mm 的位置都要在臂展内。服务器检查接近、下降、上提三段轨迹。**这条命令不运动。**

想复用上次的画框和桌面，在末尾加 `--scene data/observations/wrist_时间戳`。另加 `--table` 可改用当前登记的桌面。

同类器械反复使用时，把实测值填入 [instruments.yaml](../../configs/instruments.yaml) 对应类别的 `height_mm` 和 `width_mm`。例如类别 01 已填好尺寸，就可以用 `--class-id 01` 替换命令中的 `--height-mm "$H" --width-mm "$W"`。同时传入时以命令行为准。

## 3　执行抓取

机械臂已使能，人员离开运动范围后，在刚才输入尺寸的服务器终端运行。**重新画框并按回车，规划通过后真机会直接运动。**

```bash
"$py" -m dragonclaw.skills grasp tool2 --height-mm "$H" --width-mm "$W"
```

ORA 规划到抓取点上方 60 mm。服务器按两指实际开口检查竖直升降路径，一次下发三段轨迹。Mac 控制夹爪预张开，移到上方，下降，闭合。反馈夹住才原路上提，再读一次夹爪状态。检查范围限于机械臂模型和相机可见的有效深度。

| 返回值 | 现场结果 |
|---|---|
| `grasped` | 提起后仍夹住，保持夹持 |
| `empty` | 夹空，停在抓取位置 |
| `dropped` | 夹取时报告掉落，或上提后已松脱 |

## 4　记录试夹结果

`tool2` 是实物编号，`--class-id` 指定 [D1 器械类别](../../docs/generalDesign/数据集设计.md)。夹爪默认在夹持段两侧各多开 5 mm，最大开口 37 mm，夹持力和速度初值为 20%。

服务器 `data/ora/e05_pro/plans/时间戳/grasp.json` 记录选点、夹爪命令和执行反馈。`contact.npz` 保存下降轨迹和器械的碰撞模型数据。

模块 A 接入后，直接传入[同一帧的检测结果](locate.md)。可给每件器械提供 `class_id`，省略时使用 `class_probs` 中概率最高的类别。数组按 01～16 排列。

```python
from dragonclaw.skills import grasp

result = grasp("tool2", observation=obs, detections=detections,
               height_mm=H, width_mm=W, plan_only=True)
```

下一步按[第四批](place.md)放回原位或放到指定区域。指定区域时，在抓取前先登记放置区。
