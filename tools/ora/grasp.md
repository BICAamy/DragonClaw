# Step 4.4 第三批　抓取一件器械

## 1　核对夹爪开合方向

当前夹爪开合轴角度实测为 **22.93°**。夹爪相对法兰的安装方向没变，直接进入第 2 步。重新安装夹爪后，按下面的方法复测。

1. 先退出相机服务。在 Mac 的 `robot` 环境运行 `python -m dragonclaw.robot.gripper`，夹爪已初始化时输入 `open`。
2. 保持机械臂不动。另开一个 `robot` 终端，运行下面的命令。在相机画面中点击全开时一个指尖上容易辨认的角点。

   ```bash
   sudo "$(command -v python)" -m dragonclaw.calib.jaw_angle
   ```

3. 在夹爪终端输入 `close`，全闭后在第二个窗口点击同一个点。把输出填入 [e05_pro.yaml](../../configs/e05_pro.yaml) 的 `gripper.jaw_angle_deg`，同步到服务器。夹爪终端输入 `open`，再输入 `quit`。

## 2　先看规划

按[第一批第 1、2 步](observe.md)启动 Mac 服务并登录服务器。先选一件手柄较厚、深度清晰的器械，平放在桌上。夹爪已初始化且空载。

```bash
CUDA_VISIBLE_DEVICES=0 ../ora-runtime/ORA/.venv/bin/python -m dragonclaw.skills grasp tool1 --plan-only
```

在 Mac 框住整件器械，按回车。服务器打印抓取中心、开口和夹持力，检查接近、下降、上提三段轨迹。**这条命令不运动。** 想复用[第二批](locate.md)的框，在命令末尾加 `--scene data/observations/wrist_时间戳`。

已用标定板[登记桌面](locate.md)时，规划和执行均可加 `--table`。这样框外没有桌面深度也能测量器械高度。抓取使用实测杆身和夹持截面，只有轮廓估计时请拉开拍摄距离重拍。

## 3　执行抓取

机械臂已使能，人员离开运动范围后，在服务器运行。**重新画框并按回车，规划通过后真机会直接运动。**

```bash
CUDA_VISIBLE_DEVICES=0 ../ora-runtime/ORA/.venv/bin/python -m dragonclaw.skills grasp tool1
```

ORA 规划到抓取点上方 60 mm。服务器按两指实际开口检查竖直升降路径，一次下发三段轨迹。Mac 控制夹爪预张开，移到上方，下降，闭合。反馈夹住才原路上提，再读一次夹爪状态。检查范围限于机械臂模型和相机可见的有效深度。

| 返回值 | 现场结果 |
|---|---|
| `grasped` | 提起后仍夹住，保持夹持 |
| `empty` | 夹空，停在抓取位置 |
| `dropped` | 夹取时报告掉落，或上提后已松脱 |

## 4　记录试夹结果

`tool1` 是这件实物的编号。加 `--class-id 01` 可指定 [D1 器械类别](../../docs/generalDesign/数据集设计.md)。[instruments.yaml](../../configs/instruments.yaml) 中 16 类的实测值暂为空。默认根据抓取处宽度每侧多开 5 mm，最大 37 mm，夹持力和速度先用 20%。试夹后按类别填写，例如 `"01": {opening_mm: 24, force: 20}`。

服务器 `data/ora/e05_pro/plans/时间戳/grasp.json` 记录选点、夹爪命令和执行反馈。`contact.npz` 保存下降轨迹和抓取中心坐标系下的器械可见点。

模块 A 接入后，直接传入[同一帧的检测结果](locate.md)。可给每件器械提供 `class_id`，省略时使用 `class_probs` 中概率最高的类别。数组按 01～16 排列。

```python
from dragonclaw.skills import grasp

result = grasp("tool1", observation=obs, detections=detections, plan_only=True)
```

下一步按[第四批](place.md)放回原位或放到指定区域。指定区域时，在抓取前先登记放置区。
