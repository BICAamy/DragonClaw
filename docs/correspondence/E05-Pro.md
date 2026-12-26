# E05-Pro 机械臂通信说明（DragonClaw）



Mac 作为 TCP 客户端连接控制箱，已确认控制箱 IP 为 `192.168.0.10`。端口决定通信方式：

| 端口 | 用途 | 频率 |
| --- | --- | --- |
| 10003 | 机械臂命令、末端 Modbus 寄存器读写（夹爪） | 发一条命令，回一条回复，没有固定推送频率 |
| 10001 | 快速命令与回复，支持部分查询命令 | 同样是请求—回复；SDK 会查询快口及其命令列表并自动分流 |
| 10004 | 持续推送 JSON DataSheet 状态 | 每 50 ms 一帧，即 **20 Hz** |
| 10005 | 持续推送 JSON DataSheet 状态 | 每 100 ms 一帧，即 **10 Hz** |
| 10006 | 持续推送 JSON DataSheet 状态 | 每 200 ms 一帧，即 **5 Hz** |

**夹爪也走 `10003`。** Mac 发文本命令给控制箱，控制箱通过机械臂末端 RS485 接口与 [PGC-50-35](PGC-50-35.md) 通信。第 3.29、3.30 节分别介绍读取状态和写入目标。

ORA 整段轨迹走 `10003`。Mac 分批上传，设定更新周期为 4 ms（250 Hz）。命令见第 3.31 节。

控制器内部循环/EtherCAT 通信频率、DataSheet 推送频率、Mac 目标点发送频率，是三个不同的指标。

依据：[V6 通信协议](../roboArm/HuayanRobotV6控制通信协议接口_V1.0.19.1.pdf)，PDF 第 18 页。

## 1. 接收包数据结构（E05-Pro → Computer）

### 1.1 查询回复：`read_state.py` 使用的方式

命令和回复使用 **ASCII 字符串**，字段以英文逗号分隔，以 `,;` 结束。例如，查询位姿成功后返回：

```text
ReadActPos,OK,J1,J2,J3,J4,J5,J6,X,Y,Z,Rx,Ry,Rz,TcpX,TcpY,TcpZ,TcpRx,TcpRy,TcpRz,UcsX,UcsY,UcsZ,UcsRx,UcsRy,UcsRz,;
```

上面的名字代表对应数值；真实回复会填入数字。解析后可以理解为：

```cpp
struct ReadActPosReply
{
    std::string command;      // ReadActPos
    std::string status;       // OK
    double joints_deg[6];     // J1～J6 实际关节角，单位 °
    double pose[6];           // X/Y/Z/Rx/Ry/Rz，单位 mm、°
    double tcp[6];            // 当前工具坐标配置，单位 mm、°
    double ucs[6];            // 当前用户坐标配置，单位 mm、°
};
```

**结构体仅用于解释解析结果，线上传输的是前面的字符串。** `double` 参数在这里传输的是数字文本，不是直接发送 8 字节浮点数的内存。

失败回复示例：

```text
ReadActPos,Fail,20018,command forbidden in this state,;
```

没有返回数据的命令，成功回复例如 `StartServo,OK,;`。`OK` 表示本次命令调用成功；运动类命令还需要另读状态判断是否到位。

### 1.2 持续状态推送：DataSheet

连接 `10004` 后，控制箱按手册规定的周期推送状态。每帧是 **12 字节包头 + JSON 字符串**：

```text
字节位置       长度           内容
0～3           4 字节         LTBR，十六进制为 4C 54 42 52
4～7           4 字节         整帧总字节数
8～11          4 字节         JSON 字符串的字节数
12 起          可变           JSON 字符串

整帧总字节数 = 12 + JSON 字节数
```

2026-12-08 已在当前控制箱确认两个长度字段采用**小端序**。例如实际收到的包头：

```text
4C 54 42 52 | 9B 0B 00 00 | 8F 0B 00 00
   LTBR    | 总长 2971   | JSON长 2959
```

包长会随 JSON 数值的字符长度变化。TCP 可能把一帧拆成多次接收，也可能一次接收多帧，因此一次 `recv()` 不等于一帧。

在仓库根目录接收 20 帧并查看首帧完整字段：

```bash
conda activate robot
python -m dragonclaw.robot.read_datasheet --frames 20
```

`read_state.py` 使用 SDK 查询命令，`read_datasheet.py` 使用 TCP 接收推送；测试 `10004` 应运行后者，不能仅把前者的 `--port` 改成 `10004`。

本机一次 **50 帧短测**：平均收帧间隔 **50.134 ms**，约 **19.95 Hz**；间隔范围 **48.159～52.203 ms**。接收程序先收集数据，再输出 JSON，避免逐帧打印影响测量。

本次实测中，`MsgTitle.Stamp` 会连续多帧重复，约每 150 ms 变化一次。程序按 Mac 收到完整帧的时刻统计推送频率；这个时间戳字段的刷新节奏与网络推送节奏不同。

以下节选自 2026-12-08 接收的一帧真实 JSON：

```json
{
  "PosAndVel": {
    "Actual_Position": ["20.635", "-31.625", "23.042", "9.326", "118.903", "-61.541", "516.028", "222.217", "605.341", "-177.671", "9.909", "-92.648"],
    "Actual_PCS_TCP": ["516.028", "222.217", "605.341", "-177.671", "9.909", "-92.648"],
    "Actual_PCS_Base": ["516.028", "222.217", "605.341", "-177.671", "9.909", "-92.648"],
    "Actual_Joint_Velocity": ["-0.000", "-0.000", "0.020", "0.020", "-0.020", "0.020"],
    "Actual_Override": "0.600"
  },
  "StateAndError": {
    "robotState": 24,
    "robotEnabled": 0,
    "robotMoving": 0,
    "InPos": 1,
    "Error_Code": 0,
    "Error_AxisID": 0
  },
  "MsgTitle": {
    "Stamp": "1796703188004",
    "UpdateTime": "12:13:08.004"
  }
}
```

依据：[V6 通信协议](../roboArm/HuayanRobotV6控制通信协议接口_V1.0.19.1.pdf)，PDF 第 14、102～103、268～273 页。

## 2. 接收包各字段的含义

### 2.1 `ReadActPos` 回复与 SDK 列表的对应关系

SDK 去掉命令名、`OK` 和结束符后，将 24 个数值以字符串形式放入 `result`。

| 线上字段 | SDK 中的位置 | 含义 |
| --- | --- | --- |
| `ReadActPos` | 不放入 `result` | 回复对应的命令名 |
| `OK` / `Fail` | 由 SDK 转成函数返回码 | 本次命令成功或失败 |
| `J1`～`J6` | `result[0:6]` | 六个实际关节角，单位 ° |
| `X,Y,Z` | `result[6:9]` | 当前用户坐标和工具设置下的末端位置，单位 mm |
| `Rx,Ry,Rz` | `result[9:12]` | 对应的末端姿态角，单位 ° |
| `TcpX`～`TcpRz` | `result[12:18]` | 当前 TCP 的配置参数，即工具相对法兰的变换，单位 mm、° |
| `UcsX`～`UcsRz` | `result[18:24]` | 当前 UCS 的配置参数，即用户坐标系相对 Base 的变换，单位 mm、° |

`result[6:12]` 是实际末端位姿；后两组是所用坐标系的配置参数。TCP、UCS 设置会影响位姿数值，使用时与示教器上的当前设置对照。

### 2.2 DataSheet：位置、速度与时间

下面使用 `分组.字段` 表示 JSON 内的访问路径。厂家示例中的不少数值带引号，计算前要转成 `float` 或 `int`。

| JSON 字段 | 含义 |
| --- | --- |
| `PosAndVel.Actual_Position` | 12 项；前 6 项为关节角，后 6 项为当前用户坐标和工具设置下的末端位姿 |
| `PosAndVel.Actual_PCS_TCP` | 手册定义的当前工具坐标下的笛卡尔位姿，单位 mm、° |
| `PosAndVel.Actual_PCS_Base` | 基于 Base 坐标系的笛卡尔位姿，单位 mm、° |
| `PosAndVel.Actual_PCS_Tool` | 厂家标记为新版本不再提供的旧字段 |
| `PosAndVel.Actual_Joint_Current` | 六个关节的实际电流，单位 A |
| `PosAndVel.Actual_Joint_Velocity` | 六个关节的实际速度，单位 °/s |
| `PosAndVel.Actual_Joint_Acceleration` | 六个关节的实际加速度，单位 °/s² |
| `PosAndVel.Actual_Override` | 当前速度倍率，0～1；例如 0.1 表示 10% |
| `MsgTitle.Stamp` | 控制箱的绝对时间戳，单位 ms |
| `MsgTitle.UpdateTime` | 控制箱时间的可读字符串，例如 `11:41:02.228` |

### 2.3 DataSheet：运行状态

| `StateAndError` 内的字段 | 含义 |
| --- | --- |
| `robotState` | 状态机编号，例如 25 为运动中、33 为就绪 |
| `robotEnabled` | 使能状态：0 未使能，1 已使能 |
| `robotPaused` | 暂停状态：0 未暂停，1 已暂停 |
| `robotMoving` | 运动状态：0 未运动，1 运动中 |
| `robotBlendingDone` | 路点运动完成标志：0 未完成，1 完成 |
| `InPos` | 到位标志：0 未到位，1 到位 |
| `Error_Code` | 当前错误码，0 表示无错误 |
| `Error_AxisID` | 错误关节编号 |
| `IsReduceMode` | 是否处于缩减模式 |
| `IsFreeDriveMode` | 是否处于零力示教模式 |
| `AutoMode` | 自动运行模式状态 |
| `BrakeState` | 各轴抱闸状态，0 抱闸、1 松闸 |
| `nAxisStatus` / `nAxisErrorCode` | 各轴的状态和错误码 |
| `nAxisGroupStatus` / `nAxisGroupErrorCode` | 轴组的状态和错误码 |
| `nResetSafeSpace` | 超出安全空间后，是否向安全空间返回的状态 |

### 2.4 DataSheet：其余分组

这些也属于厂家定义的数据内容；当前读位姿程序没有使用它们。

| 分组 | 主要字段与含义 |
| --- | --- |
| `EndIO` | `EndDI`/`EndDO`：末端数字输入/输出；`EndButton`：末端按钮；`EnableEndBTN`：按钮使能；`EndAI`：末端模拟输入 |
| `ElectricBoxIO` | `BoxCI`/`BoxCO`：可配置输入/输出；`BoxDI`/`BoxDO`：通用数字输入/输出；`Conveyor`：传送带位置 mm；`Encode`：编码器值 |
| `ElectricBoxAnalogIO` | `BoxAnalogOutMode_1/2`：输出模式，0 关闭、1 电压、2 电流；`BoxAnalogOut_1/2`、`BoxAnalogIn_1/2`：对应通道的数值 |
| `FTData` | `FTControlState`：力控是否开启；`FTData`/`FTSrcData`：标定后/原始六维力数据，前三项 N、后三项 N·m |
| `HardLoad` | EtherCAT 帧数、通信频率、丢帧/错误数，电箱电压电流，各关节温度和电压 |
| `modbus` | 各 Modbus 从站的连接状态 `connectStatus` 和错误码 `errorCode`。夹爪开口和夹持状态用 `10003` 的 `ReadHoldingRegisters` 查询 |
| `RobotAuthorization` | 设备序列号、MAC、授权状态与剩余时间等设备信息 |
| `SafePlane` / `ConstraintArea` | 区域名称 `Name`、距离 `Distance`、运动趋势 `Trendency` |
| `Script` | 脚本错误码、是否变化、当前指令 ID、调用栈、全局变量 |
| `pluginsdata` | 插件运行信息 |

完整字段表见 [V6 通信协议](../roboArm/HuayanRobotV6控制通信协议接口_V1.0.19.1.pdf) PDF 第 268～274 页；`ReadActPos` 的 SDK 下标见 [Python SDK 手册](../roboArm/HuayanRobot_Library_Python_V1.1.1.1.pdf) PDF 第 129～130 页。

## 3. 发送包数据结构（Computer → E05-Pro）

以下只列常用命令。报文使用英文逗号分隔字段，以 `,;` 结束；

关节角和姿态角单位为 °

位置单位为 mm。

### 3.1 使能：命令名 + 机器人编号

```text
GrpEnable,0,;
```

- `GrpEnable`：使能机器人。
- `0`：机器人编号。

### 3.2 失能：命令名 + 机器人编号

```text
GrpDisable,0,;
```

- `GrpDisable`：关闭机器人使能。
- `0`：机器人编号。

### 3.3 读取位姿：命令名 + 机器人编号

```text
ReadActPos,0,;
```

- `ReadActPos`：查询关节角、TCP 位姿、工具坐标配置和用户坐标配置。
- `0`：机器人编号。

### 3.4 读取运行状态：命令名 + 机器人编号

```text
ReadRobotState,0,;
```

- `ReadRobotState`：查询使能、运动、错误、暂停、急停和到位等状态。
- `0`：机器人编号。

### 3.5 停止运动：命令名 + 机器人编号

```text
GrpStop,0,;
```

- `GrpStop`：停止当前运动。
- `0`：机器人编号。

### 3.6 复位：命令名 + 机器人编号

```text
GrpReset,0,;
```

- `GrpReset`：复位机器人状态、清除错误。
- `0`：机器人编号。

### 3.7 暂停运动：命令名 + 机器人编号

```text
GrpInterrupt,0,;
```

- `GrpInterrupt`：暂停当前运动，可用 `GrpContinue` 继续。
- `0`：机器人编号。

### 3.8 继续运动：命令名 + 机器人编号

```text
GrpContinue,0,;
```

- `GrpContinue`：继续已暂停的运动。
- `0`：机器人编号。

### 3.9 开启拖动示教：命令名 + 机器人编号

```text
GrpOpenFreeDriver,0,;
```

- `GrpOpenFreeDriver`：开启零力示教，可以用手拖动机械臂。
- `0`：机器人编号。

### 3.10 关闭拖动示教：命令名 + 机器人编号

```text
GrpCloseFreeDriver,0,;
```

- `GrpCloseFreeDriver`：退出零力示教。
- `0`：机器人编号。

### 3.11 启动在线伺服：机器人编号 + 周期或刚度 + 前瞻时间

```text
StartServo,0,T_or_gain,lookahead,;
```
手动伺服测试用 `PushServoJ` 或 `PushServoP` 持续更新目标。整段轨迹用第 3.31 节的独立接口。

- `StartServo`：启动在线伺服。
- `0`：机器人编号。
- `T_or_gain`：更新周期（s）或刚度增益，版本区别见 4.2。
- `lookahead`：前瞻时间，单位 s。

### 3.12 发送关节目标：机器人编号 + 六个关节角

```text
PushServoJ,0,J1,J2,J3,J4,J5,J6,;
```

- `PushServoJ`：发送在线伺服的关节目标。
- `0`：机器人编号。
- `J1`～`J6`：六个目标绝对关节角，单位 °。

这是每个伺服周期的采样目标。测试程序 `joint J1 J2 J3 J4 J5 J6 [V]` 会先生成平滑的中间点，`V` 是最大关节角速度（°/s），默认按关节点动取 10；加速度为 10°/s²。

### 3.13 发送 TCP 目标：机器人编号 + 位姿 + 用户坐标 + 工具坐标

```text
PushServoP,0,X,Y,Z,Rx,Ry,Rz,UcsX,UcsY,UcsZ,UcsRx,UcsRy,UcsRz,TcpX,TcpY,TcpZ,TcpRx,TcpRy,TcpRz,;
```

- `PushServoP`：发送在线伺服的 TCP 目标位姿。
- `0`：机器人编号。
- `X/Y/Z`：目标位置，单位 mm。
- `Rx/Ry/Rz`：目标姿态，单位 °。
- `UcsX/UcsY/UcsZ`：用户坐标系相对基坐标系的位置，单位 mm。
- `UcsRx/UcsRy/UcsRz`：用户坐标系相对基坐标系的姿态，单位 °。
- `TcpX/TcpY/TcpZ`：工具坐标系相对法兰的位置，单位 mm。
- `TcpRx/TcpRy/TcpRz`：工具坐标系相对法兰的姿态，单位 °。

此报文不带移动速度参数，整段运动应先规划成连续的小步目标，再逐点发送。测试程序 `tcp X Y Z Rx Ry Rz [V]` 的 `V` 是最大平移速度（mm/s），默认按空间连续点动取 30；平移加速度为 20 mm/s²。姿态角各分量按 10°/s、10°/s² 规划。

程序启动伺服前发送 `SetOverride,0,0.8,;`，将控制箱速度倍率设为 80%。

发包频率与移动速度分开设置：例如 50 Hz、匀速 10 mm/s，对应每 20 ms 更新一次、相邻点约差 0.2 mm。

### 3.14 运动到指定点：机器人编号 + 目标点 + 运动参数

```text
WayPoint,0,X,Y,Z,Rx,Ry,Rz,J1,J2,J3,J4,J5,J6,tcp_name,ucs_name,velocity,acc,radius,move_type,use_joint,seek,io_bit,io_state,cmd_id,;
```

- `WayPoint`：执行一次规划运动。
- `0`：机器人编号。
- `X/Y/Z`：目标位置，单位 mm。
- `Rx/Ry/Rz`：目标姿态，单位 °。
- `J1`～`J6`：目标关节角或逆解参考角，单位 °，由 `use_joint` 决定。
- `tcp_name`：示教器中保存的工具坐标系名称，例如 `TCP`。
- `ucs_name`：示教器中保存的用户坐标系名称，例如 `Base`。
- `velocity`：最大速度，关节运动用 °/s，直线运动用 mm/s。
- `acc`：最大加速度，关节运动用 °/s²，直线运动用 mm/s²。
- `radius`：过渡半径，单位 mm。
- `move_type`：`0` 为关节运动，`1` 为直线运动。
- `use_joint`：关节运动时，`1` 直接使用关节角目标，`0` 使用位姿目标并以关节角作逆解参考；直线运动使用位姿目标。
- `seek`：`0` 关闭 DI 检测；`1` 开启，指定输入达到 `io_state` 时停止运动。
- `io_bit`：检测的电箱 DI 通道，范围 0～7。
- `io_state`：检测的目标电平，`0` 为低电平，`1` 为高电平。
- `cmd_id`：自定义路点编号。

### 3.15 关节相对运动：机器人编号 + 关节编号 + 方向 + 角度

```text
MoveRelJ,0,axis,direction,angle,;
```

- `MoveRelJ`：让指定关节转动一段角度。
- `0`：机器人编号。
- `axis`：关节编号，0～5 对应 J1～J6。
- `direction`：`0` 为负方向，`1` 为正方向。
- `angle`：转动角度，单位 °。

### 3.16 空间相对运动：机器人编号 + 方向轴 + 正负方向 + 距离 + 坐标模式

```text
MoveRelL,0,axis,direction,distance,tool_motion,;
```

- `MoveRelL`：执行空间相对运动。
- `0`：机器人编号。
- `axis`：方向轴编号，0～5 对应 X/Y/Z/Rx/Ry/Rz。
- `direction`：`0` 为负方向，`1` 为正方向。
- `distance`：移动量，平移轴用 mm，旋转轴用 °。
- `tool_motion`：`0` 按当前用户坐标系运动，`1` 按工具坐标系运动。

### 3.17 设置速度比例：机器人编号 + 比例

```text
SetOverride,0,ratio,;
```

- `SetOverride`：在停止运动时设置整体速度比例。
- `0`：机器人编号。
- `ratio`：速度比例，范围 0.01～1，例如 `0.2` 表示 20%。

### 3.18 读取速度比例：命令名 + 机器人编号

```text
ReadOverride,0,;
```

- `ReadOverride`：查询当前速度比例。
- `0`：机器人编号。

### 3.19 设置末端负载：机器人编号 + 质量 + 质心偏移 + 保存模式

```text
SetPayload,0,mass,cx,cy,cz,1,;
```

- `SetPayload`：设置末端负载。
- `0`：机器人编号。
- `mass`：负载质量，单位 kg。
- `cx/cy/cz`：质心 XYZ 偏移，单位 mm。
- 末尾的 `1`：修改并保存质量、质心；填 `3` 时只修改并保存质量。

### 3.20 读取末端负载：命令名 + 机器人编号

```text
ReadPayload,0,;
```

- `ReadPayload`：查询当前设置的负载质量和质心偏移。
- `0`：机器人编号。

### 3.21 设置工具坐标系：机器人编号 + 六个配置值

```text
SetCurTCP,0,TcpX,TcpY,TcpZ,TcpRx,TcpRy,TcpRz,;
```

- `SetCurTCP`：设置当前工具坐标系，重启后失效。
- `0`：机器人编号。
- `TcpX/TcpY/TcpZ`：工具坐标系相对法兰的位置，单位 mm。
- `TcpRx/TcpRy/TcpRz`：工具坐标系相对法兰的姿态，单位 °。

### 3.22 读取工具坐标系：命令名 + 机器人编号

```text
ReadCurTCP,0,;
```

- `ReadCurTCP`：查询当前工具坐标系相对法兰的六个配置值。
- `0`：机器人编号。

### 3.23 设置用户坐标系：机器人编号 + 六个配置值

```text
SetCurUCS,0,UcsX,UcsY,UcsZ,UcsRx,UcsRy,UcsRz,;
```

- `SetCurUCS`：设置当前用户坐标系，重启后失效。
- `0`：机器人编号。
- `UcsX/UcsY/UcsZ`：用户坐标系相对基坐标系的位置，单位 mm。
- `UcsRx/UcsRy/UcsRz`：用户坐标系相对基坐标系的姿态，单位 °。

### 3.24 读取用户坐标系：命令名 + 机器人编号

```text
ReadCurUCS,0,;
```

- `ReadCurUCS`：查询当前用户坐标系相对基坐标系的六个配置值。
- `0`：机器人编号。

### 3.25 设置电箱数字输出：命令名 + 通道 + 电平

```text
SetBoxDO,channel,value,;
```

- `SetBoxDO`：设置控制箱通用数字输出。
- `channel`：DO 通道编号，范围 0～7。
- `value`：`0` 为低电平，`1` 为高电平。

### 3.26 读取电箱数字输入：命令名 + 通道列表

```text
ReadBoxDI,0,1,2,3,4,5,6,7,;
```

- `ReadBoxDI`：读取电箱通用数字输入。
- `0,1,2,3,4,5,6,7`：要读取的 DI 通道编号；只查 2 号通道时发送 `ReadBoxDI,2,;`。

### 3.27 设置末端数字输出：机器人编号 + 通道 + 电平

```text
SetEndDO,0,channel,value,;
```

- `SetEndDO`：设置机械臂末端数字输出。
- `0`：机器人编号。
- `channel`：末端 DO 通道编号，范围 0～2。
- `value`：`0` 为低电平，`1` 为高电平。

### 3.28 读取末端数字输入：机器人编号 + 通道列表

```text
ReadEI,0,0,1,2,;
```

- `ReadEI`：读取末端数字输入。
- 第一个 `0`：机器人编号。
- 后面的 `0,1,2`：要读取的末端 DI 通道编号；只查 2 号通道时发送 `ReadEI,0,2,;`。

### 3.29 读取末端 Modbus 寄存器（查询夹爪状态）

```text
ReadHoldingRegisters,0,1,3,512,3,;
```

- `ReadHoldingRegisters` 让控制箱读取末端设备的寄存器。
- `0` 是机器人编号，`1` 是夹爪的 Modbus 站号。
- 第一个 `3` 是功能码，表示读取保持寄存器。
- `512` 是起始地址，对应夹爪手册中的 `0x0200`。
- 最后的 `3` 是读取数量，依次读取初始化状态、夹持状态和实际开口位置。

在 Mac 上运行 `python -m dragonclaw.robot.gripper --state` 即可查询一次。下面是夹爪初始化前的实测回复。

```text
ReadHoldingRegisters,OK,0,65535,875,;
```

`OK` 表示读取成功。`0` 表示未初始化，`65535` 是手册未定义的夹持状态，`875` 是位置原值。初始化后，夹持状态 `0/1/2/3` 分别表示运动中、到位未夹物、夹住、掉落。

### 3.30 写入末端 Modbus 寄存器（控制夹爪）

以 `move 500` 为例，目标是让夹爪半开。

```text
WriteHoldingRegisters,0,1,6,259,1,500,;
```

- `WriteHoldingRegisters` 让控制箱写入末端设备的寄存器。
- `0` 是机器人编号，第一个 `1` 是夹爪站号。
- `6` 是功能码，表示写入单个保持寄存器。
- `259` 是目标位置地址 `0x0103`，后面的 `1` 表示写入 1 个寄存器。
- `500` 是目标位置，范围为 `0`（全闭）到 `1000`（全开）。

写入成功时控制箱回复 `WriteHoldingRegisters,OK,;`。这只表示目标已写入。程序随后用第 3.29 节的命令查询实际位置和夹持状态，判断动作是否完成。

这两条命令适用于 EtherCAT 总线版末端 I/O。读写协议见 [V6 通信协议第 4.15.2～4.15.3 节](../roboArm/HuayanRobotV6控制通信协议接口_V1.0.19.1.pdf#page=262)，其他夹爪命令见 [PGC-50-35 通信说明](PGC-50-35.md)第 4.1 节。

### 3.31 分批发送整段关节轨迹

[bridge.py](../../dragonclaw/robot/bridge.py) 在每次运动任务开始前发送一次 `SetOverride,0,0.8,;`。接近、下降、上提共用这次设置。ORA 的速度上限和 4 ms 采样周期保持不变。

| 命令 | 字段含义 |
|---|---|
| [`InitServoEsJ,0,;`](https://docs.huayan-robotics.com/robotdocs/communication_protocol/servo-motion/initservoesj.html) | 清空轨迹缓冲区，容量 5000 点 |
| [`ReadServoEsJState,0,;`](https://docs.huayan-robotics.com/robotdocs/communication_protocol/servo-motion/readservoesjstate.html) | 回复中的三个数依次是写入状态（0 可写，1 暂停写入）、下一点索引、累计收点数 |
| [`PushServoEsJ,0,N,序号,J1,J2,J3,J4,J5,J6,...,;`](https://docs.huayan-robotics.com/robotdocs/communication_protocol/servo-motion/pushservoesj.html) | 每批 N 个点，最多 500 个。全程从 0 连续编号，每点带 6 个绝对关节角（°） |
| [`StartServoEsJ,0,0.004,0.05,;`](https://docs.huayan-robotics.com/robotdocs/communication_protocol/servo-motion/startservoesj.html) | 设定更新周期 4 ms，前瞻时间 50 ms |

例如 2811 个点分 6 批上传。每段初始化后，Mac 等 50 ms 再查询，确认缓冲区已清空且可写才发第一批。每批发完后每隔 25 ms 查询一次。剩余点数 = 累计收点数 − 下一点索引。

若首批发出后连续 20 次都回复 `0,0,0`，Mac 确认机械臂仍在起点待机后，重新初始化，从第 0 点装载一次。已收过部分点、已启动伺服或重装仍失败时，不再重发。

两个时间都从发送 `StartServoEsJ` 开始计时。剩余点数为 0 时记录缓冲区取空时间。Mac 用 [`ReadRobotState`](https://docs.huayan-robotics.com/robotdocs/communication_protocol/state/readrobotstate.html) 读取到位标志，用 `ReadActPos` 对照轨迹末点。到位标志为 1 且六个关节各自误差 ≤ 0.05° 时，记下持续满足条件的起始时间。每段结束后，等 [`ReadCurFSM`](https://docs.huayan-robotics.com/robotdocs/communication_protocol/state/readcurfsm.html) 返回 33（待机），再复核关节角并进入下一段。

依据：[V6 通信协议](../roboArm/HuayanRobotV6控制通信协议接口_V1.0.19.1.pdf)第 4 章；`StartServo` 的新参数含义见 [Python SDK 手册](../roboArm/HuayanRobot_Library_Python_V1.1.1.1.pdf)的 Servo 章节。

