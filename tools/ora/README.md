# Step 4.3　用 ORA 规划一段运动

服务器算出从当前关节角到目标抓取中心的整段轨迹。**本步只保存轨迹，机械臂和夹爪不会动作。**

## 1　安装规划环境

把项目代码同步到服务器。考虑到实验室访问 GitHub 较慢，可以先在 Mac 的项目根目录上传已下载的 cuRobo 源码包。

```bash
scp data/ora/curobo-d17b54ce.pack 5090:/home/ubuntu/LSL/DragonClaw/data/ora/
```

在服务器执行一次。没有上传源码包时，脚本会从 GitHub 下载。

```bash
cd /home/ubuntu/LSL/DragonClaw
CUDA_VISIBLE_DEVICES=0 bash tools/ora/setup_motion.sh
```

脚本更新 4.2 的模型副本，在 `../ora-runtime/` 下建立两个独立环境。[cuRobo](https://github.com/NVlabs/curobo/tree/d17b54ce32cba095c0b000c4c58777075d11de0e) 在 `motion-gpu` 里求逆解、检查碰撞和规划路径。[ORA 的定时程序](https://github.com/fast-rua/ORA/tree/ccd1801ebec262ad5764af163519c14260c943a4/ora/environment/planners/timing) 在 `motion-timing` 里用 TOPP-RA 分配时间，平滑沿路径前进的速度，再用 Ruckig 校验。

## 2　服务器先跑一条短轨迹

```bash
CUDA_VISIBLE_DEVICES=0 ../ora-runtime/ORA/.venv/bin/python -m dragonclaw.robot.ora_plan \
  --recorded --delta 0 0 10
```

`--recorded` 使用[第一组实测关节角](../../assets/robots/E05-Pro-FK/readings.json)。抓取中心在 Base 下从 `[532.398, -129.552, 270.623]` 移到 `[532.398, -129.552, 280.623]` mm，朝向不变。未装腕部相机时也能运行，此时只检查机械臂和夹爪的自碰撞。

看到 **规划通过** 后，打开终端打印的 `data/ora/e05_pro/plans/时间戳/`。

- `trajectory.csv` 每行是时间（秒）和 J1～J6 的绝对关节角（度），相邻两行间隔 4 ms。
- `plan.json` 保留 ORA 完整结果，关节角用弧度，供后续轨迹下发使用。

换起点时，在 Mac 运行 `python -m dragonclaw.robot.read_state`，用 `--start J1 J2 J3 J4 J5 J6` 替换 `--recorded`。指定终点时，用 `--goal X Y Z RX RY RZ` 替换 `--delta 0 0 10`。目标为 Base 下的 **GraspTCP**，单位 mm、°。示教器选中针尖 TCP 时，两者相距 100.64 mm。

## 3　加入相机看到的障碍物

先装牢并[标定腕部 D455](../../docs/calibration/腕部相机标定步骤.md)，把 `configs/calib.yaml` 同步到服务器。每次规划会用当前标定生成本次的碰撞模型。

在 Mac 项目根目录采集 D455 深度图和关节角。采集时保持机械臂静止、夹爪已初始化且空载。

```bash
conda activate robot
sudo "$(command -v python)" -m dragonclaw.robot.motion_scene
scp data/ora/scene.npz 5090:/home/ubuntu/LSL/DragonClaw/data/ora/
```

在服务器使用同一份现场数据规划。

```bash
CUDA_VISIBLE_DEVICES=0 ../ora-runtime/ORA/.venv/bin/python -m dragonclaw.robot.ora_plan \
  --scene data/ora/scene.npz --delta 0 0 10
```

服务器通过 [RealSense 深度到彩色相机的外参](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_sensor.h#L107-L111)和手眼标定，将深度点换到 Base 下，逐点检查自碰撞及可见障碍物。相机盲区和无效深度区仍是未知区域。

完成[全局 D457 标定](../../docs/calibration/全局相机标定步骤.md)并同步 `configs/calib.yaml` 后，可在 Mac 的采集命令末尾加 `--cameras global` 仅用全局相机。两台均已标定时，加 `--cameras wrist global` 使用双视角。

当前按[项目配置](../../configs/e05_pro.yaml)要求整段不超过 60 s，抓取中心终点误差不超过 2 mm、1°。这是模型计算误差，实物到位精度需单独测量。
