# Step 4.4 第一批　腕部和全局观察

Mac 接好相机和控制箱，退出 RealSense Viewer。完成[全局标定](../../docs/calibration/全局相机标定步骤.md)后，把更新的 `configs/calib.yaml` 同步到服务器，重启 Mac 的 `bridge`。

## 1　在 Mac 启动服务

打开第一个终端，运行后保持窗口打开。

```bash
cd ~/Documents/DragonClaw
conda activate robot
sudo "$(command -v python)" -m dragonclaw.robot.bridge
```

## 2　在 Mac 打开第二个终端，登录服务器

```bash
cd ~/Documents/DragonClaw
bash tools/ora/connect.sh
```

脚本用 SSH 别名 `5090` 登录，进入服务器的 DragonClaw 目录。后面的命令都在这个窗口运行。

## 3　原位拍照

```bash
py=../ora-runtime/ORA/.venv/bin/python
"$py" -m dragonclaw.skills observe wrist
"$py" -m dragonclaw.skills observe global
```

两条命令先后拍照，只读状态，期间保持机械臂和场景静止。腕部应显示 `252222300139`，全局应显示 `262522300430`。单独测试一个视角时只运行对应的命令。

每次拍摄在服务器 `data/observations/wrist_时间戳/` 或 `data/observations/global_时间戳/` 下保存四个文件。

| 文件 | 用途 |
|---|---|
| `rgb.png` | 640 × 480 彩色图，后续用于画框或识别 |
| `depth_mm.png` | 与彩色图同一像素位置的深度，16 位毫米值，0 表示无有效深度 |
| `state.json` | 帧号、时间戳、相机参数、关节角、TCP 位姿和夹爪状态 |
| `scene.npz` | 完整采集包，含原始深度，可直接给 `ora_plan --scene` 使用 |

已启动[本地 Qwen 服务](models.md)时，可用两张新图测试决策。模型只返回技能调用。

```bash
"$py" -m dragonclaw.agent propose --provider-profile dc-local --wrist latest --global latest
```

## 4　换个位置再拍（腕部）

**这条命令会让真机运动。** 机械臂已使能、夹爪已初始化且空载，确认上方有空间后运行。抓取中心沿基座 +Z 抬高 10 mm，朝向不变。

```bash
CUDA_VISIBLE_DEVICES=0 ../ora-runtime/ORA/.venv/bin/python -m dragonclaw.skills observe wrist --delta 0 0 10
```

服务器先用当前画面规划，通过后整段发给 Mac。实测到位后再拍一张，终端打印新图目录。规划失败时只保留起点画面。碰撞检查覆盖机械臂自身和腕部相机看得见的深度区域。

想回到之前的观察位，就把 `--delta 0 0 10` 换成 `--goal X Y Z RX RY RZ`。六个数直接复制那次拍摄输出的“抓取中心 Base 位姿”（mm、°），也可在 `state.json` 找到 `grasp_pose`。

## Python 调用

```python
from dragonclaw.skills import observe

obs = observe("wrist")
rgb = obs["rgb"]
depth_m = obs["aligned_depth_m"]
print(depth_m[240, 320])  # 彩色图中心像素的深度，单位 m
```

模块 A 可直接取 `rgb`、`serial` 和 `host_time_ns`。定位使用 `color_K`、`color_coeffs` 和 `T_base_color`。变换矩阵的平移单位为米。全局视角用 `observe("global")` 拍摄。

下一步使用 [locate 定位器械](locate.md)。
