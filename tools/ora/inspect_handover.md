# Step 4.4 第五批　检查与交接

第一个终端保持 Mac 的 `bridge` 运行。第二个终端沿用[第三批](grasp.md)输入实测夹持段高度 `H`、宽度 `W` 的服务器窗口。

```bash
export CUDA_VISIBLE_DEVICES=0
py=../ora-runtime/ORA/.venv/bin/python
```

## 1　空爪记录两个位置

夹爪初始化后，用示教器移动机械臂。每次停稳后执行对应命令。`teach` 只拍照并记录抓取中心的位置和朝向。

| 用示教器摆到哪里 | 在第二个终端执行 |
|---|---|
| 检查位，模拟举起器械供人查看 | `"$py" -m dragonclaw.skills teach inspect` |
| 交接位，预留接收者握住器械手柄的空间 | `"$py" -m dragonclaw.skills teach handover` |

两处都记好后，用示教器回到能看清桌面器械的观察位。位置保存在服务器 `data/ora/e05_pro/stations.json`。重新示教同名位置即可更新。规划使用起点和目的地的静态深度图，拍摄后进入画面的人或物不会自动加入规划。

## 2　抓起并检查

按[第三批](grasp.md)试夹。**以下命令默认会让真机运动。** 第一条显示“已夹住并提起”后，再执行第二条。

```bash
"$py" -m dragonclaw.skills grasp tool2 --height-mm "$H" --width-mm "$W"
"$py" -m dragonclaw.skills inspect
```

机械臂带着器械移到检查位，停稳后重新拍照，打印实际开口和照片路径。D455 和夹爪一起移动，无法靠抬高手臂改变拍摄角度。近处深度缺失时，程序用抓取时记录的器械形状推算它在新彩色图里的位置。

当前未接入模块 A，`verification` 为 `unavailable`，由现场人员看实物核对。拿错了就运行 `"$py" -m dragonclaw.skills place origin` 放回原位。

## 3　交给接收者

在第二个终端运行。

```bash
"$py" -m dragonclaw.skills handover
```

1. 机械臂到位停稳后，**第一个终端**出现接稳提示。此时夹爪仍夹着器械。
2. 接收者拿稳后，在第一个终端输入 `y` 并回车。夹爪张开，机械臂留在原位。
3. 暂时不接就直接回车。稍后重新运行 `handover`，若仍在交接位，只再次询问是否接稳。

| 交接结果 | 含义 |
|---|---|
| `waiting` | 尚未确认，保持夹持 |
| `released` | 已确认接稳，夹爪反馈已松开 |
| `dropped` | 交接前失去夹持 |
| `release_failed` | 未确认松开到位 |

## 只看整段规划

示教完成后，逐行运行，编号用上一条命令打印的时间戳替换。第一条需要在 Mac 框选器械。后两条接着上一段的规划终点计算，不拍复核图、不下发动作。

```bash
"$py" -m dragonclaw.skills grasp tool2 --height-mm "$H" --width-mm "$W" --plan-only
"$py" -m dragonclaw.skills inspect --plan-only --grasp-id 抓取记录编号
"$py" -m dragonclaw.skills handover --plan-only --from-inspect 检查记录编号
```

## 后续接口

- **模块 A**　服务器调用 `inspect(recognizer=recognize, expected_class_id="06")`，或在 `inspect` 命令后加 `--recognizer 模块名:函数名 --class-id 06`。函数 `recognize(rgb, serial, host_time_ns)` 返回[定位时用的检测结果](locate.md#模块-a-接口)。检测框需覆盖手中器械过半的可见投影点。结果保留 `class_probs`，概率最高的类别与期望类别一致时为 `matched`，不符时为 `mismatch`，此时暂停交接。省略期望类别时沿用抓取记录。
- **全局相机**　D457 标定后用 `inspect(view="global", recognizer=recognize)` 从外部复核。
- **接稳传感器**　Mac 端用 `bridge.main(receiver_ready=wait_for_grip)` 启动服务。`wait_for_grip(object_id)` 等待本次接稳信号，返回 `True` 松爪，返回 `False` 保持夹持。

服务器将每次结果写入 `data/ora/e05_pro/plans/时间戳/` 下的 `inspect.json` 或 `handover.json`。
