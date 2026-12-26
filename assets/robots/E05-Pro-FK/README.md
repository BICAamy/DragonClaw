# Step 4.2　E05-Pro 与 PGC-50-35 适配

规划目标是两指之间的 **抓取中心**。针尖只用于标定。所有命令都在 DragonClaw 项目根目录执行。

## 1　Mac 核对模型

```bash
conda activate robot
python -m dragonclaw.robot.ora_model
```

程序用[两组历史读数](readings.json)核对坐标，再生成规划模型。全程无需连接机械臂。

| 读数 | 厂家原版位置差 | 适配后位置差 |
|---|---:|---:|
| 针尖 TCP | 3.9997 mm | 0.0444 mm |
| 工具偏移为零 | 4.0168 mm | 0.0399 mm |

表中比较控制箱当前 TCP，运行 `python assets/robots/E05-Pro-FK/check_fk.py` 可复算。上面的 `ora_model` 把两组读数都换到抓取中心，位置差为 **0.0461 mm、0.0388 mm**。它们反映计算一致性，实物精度需另测。

## 2　服务器验证 ORA

项目文件同步到服务器后，用已安装的 ORA v0.1.0 环境运行。

```bash
cd /home/ubuntu/LSL/DragonClaw
../ora-runtime/ORA/.venv/bin/python -m dragonclaw.robot.ora_model --ora ../ora-runtime/ORA
```

看到“ORA 机型配置、规划请求格式、正运动学核对通过”即完成。输出在 `data/ora/e05_pro/`，包含 `e05_pro.urdf`、`robot.yml`、`fk_parity.json`。程序在 `runtime/` 副本中注册 `e05_pro`，保留原安装。当前只验证机器人自身模型，GPU 规划见 [Step 4.3](../../../tools/ora/README.md)。

## 3　轨迹收发接口

[bridge.py](../../../dragonclaw/robot/bridge.py) 供模块 C 调用。

- 服务器调用 `submit(port, plan, gripper=None)` 下发 ORA 规划成功的整段轨迹。省略 `gripper` 时只读取夹爪状态。
- Mac 调用 `serve_once(listener, robot)`，将关节角从弧度换成度，分批写入控制箱的 ServoEsJ 缓冲区，设定更新周期 4 ms。Mac 回传关节角、设定周期、取完点和实际到位的耗时以及夹爪状态。

## 4　回实验室后

1. 在 Mac 运行 `python -m dragonclaw.robot.read_state --limits`，读取控制箱的位置、速度、加速度和加加速度上限。此命令只读。
2. 用卡尺测全闭、半开、全开时的内距，填入 [opening_mm](../../../configs/e05_pro.yaml)。核实指尖朝向、安装厚度和腕部支架尺寸。
3. 固定并标定[腕部 D455](../../../docs/calibration/腕部相机标定步骤.md) 和[全局 D457](../../../docs/calibration/全局相机标定步骤.md)，将 [calib.yaml](../../../configs/calib.yaml) 同步到服务器。程序分别读取 `wrist.T_flange_wrist` 和 `global.T_base_global`。未标定腕部相机时，模型只含机械臂和夹爪。

## 模型依据

- [华沿 Elfin-P 原文件](https://github.com/huayan-robotics/elfin_p_robot/blob/615d7d6d02094c12637f85977a708ad92304710f/elfin_description/urdf/elfin5.urdf.xacro)保留在 `source/`，许可见 `LICENSE.txt`。按[力控版尺寸图](../../../docs/roboArm/华沿机器人E05-Pro.pdf)把 J5 到法兰从 180 改为 184 mm，沿法兰 +Z 增加 4 mm。[关节额定范围](https://www.huayan-robotics.com/elfin-pro)写在 URDF 中，原文件力矩字段为 0。cuRobo 要求上下限不同，导出的运动学副本使用 `effort=1` 占位，关闭动力学计算。该值不能用作实机力矩限值。规划速度、加速度、加加速度是项目测试值。
- [机械臂 STEP](../../../docs/roboArm/E05-Pro.STEP) 按底座和六段连杆分别拟合为[碰撞球](spheres_mm.yaml)。夹爪按[原装尺寸图](../../../docs/roboClamp/PGC-50-35-O-S_2D尺寸图_v1.0_20230310.PDF)和[厂家行程](https://www.dh-robotics.com/product/pgc)建模。接近器械时 ORA 用两指扫过的整体区域检查碰撞。[竖直抓取段](../../../dragonclaw/robot/contact.py)按开合轴和预张开宽度分别检查两指，闭合时允许接触目标。
- [D455 外壳](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf#page=67)宽、高、深为 124 × 29 × 26 mm。外壳中心相对 RGB 光心的位置为估计值。支架、线缆、工作台和环境障碍物尚未建模。
- [ORA v0.1.0 适配说明](https://github.com/fast-rua/ORA/blob/ccd1801ebec262ad5764af163519c14260c943a4/docs/developer/add-backend.md)对应本项目的[机型注册补丁](../../../tools/ora/e05_pro.patch)。
