# Step 4.4 第四批　放置器械

按[第三批](grasp.md)测量夹持段高度 `H`、宽度 `W`，沿用输入这两个实测值的服务器终端。以下命令在 DragonClaw 根目录运行。

```bash
export CUDA_VISIBLE_DEVICES=0
py=../ora-runtime/ORA/.venv/bin/python
```

## 1　先试原位放回

按[第三批](grasp.md)抓起一件器械。终端显示“已夹住并提起”后运行。

```bash
"$py" -m dragonclaw.skills place origin
```

刚抓起时会沿原路径下降，松开后竖直撤回。若机械臂已移到其他位置，服务器会先规划回到原位置上方。

## 2　放到同一桌面的空白区域

沿用抓取时[登记的桌面](locate.md)。让腕部相机同时看到器械和旁边的空地。**先框空地，再框器械**。

```bash
"$py" -m dragonclaw.skills zone tray
```

在 Mac 框出一块能放下整件器械的空地，按回车。服务器把彩色框的中心和四角投影到登记的桌面，保存为 `tray`。重新登记桌面后，重新框选放置区。

```bash
"$py" -m dragonclaw.skills grasp tool2 --height-mm "$H" --width-mm "$W"
```

在 Mac 框住器械，按回车。夹住并提起后运行。

```bash
"$py" -m dragonclaw.skills place tray
```

**抓取和放置默认都会让真机运动。** 服务器沿用器械原朝向，把器械中心移到框中心。ORA 规划时计入夹爪上的器械。Mac 在搬运和下降后分别读取夹持状态，松开到位才撤回。

| 状态 | 含义 |
|---|---|
| `placed` | 已松开并撤回 |
| `dropped` | 放置前或途中失去夹持 |
| `release_failed` | 未确认松开到位 |

## 只看规划

登记好 `tray` 后，下面两条命令可以连用。把第二行的 `抓取记录编号` 换成第一行打印的时间戳。这两条命令都不下发运动。

```bash
"$py" -m dragonclaw.skills grasp tool2 --height-mm "$H" --width-mm "$W" --plan-only
"$py" -m dragonclaw.skills place tray --plan-only --grasp-id 抓取记录编号
```

Python 调用为 `register_zone("tray")`、`grasp("tool2", height_mm=H, width_mm=W)`、`place("tray")`。只在抓取返回 `grasped` 后放置。放置区保存在 `data/ora/e05_pro/zones.json`，每次放置记录在规划目录的 `place.json`。

搬运优先使用起点和放置区的静态深度图。刚抓起时沿用抓取前的画面，检查后放回时使用检查位的新画面。相机看不到的区域和拍照后新出现的障碍物无法从这些图判断。

下一步练习[检查与交接](inspect_handover.md)。
