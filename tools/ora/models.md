# Step 5　让模型看图，选出下一步技能

以下命令都在服务器执行。先用已保存的腕部彩色图即可，Mac 不需要开 bridge。模型只给出技能名和参数，机械臂和夹爪保持不动。

## 1　注册模型

```bash
cd /home/ubuntu/LSL/DragonClaw
git pull --ff-only
py=../ora-runtime/ORA/.venv/bin/python
"$py" -m dragonclaw.agent register
```

看到 3 个模型名和 6 个技能名即可。配置来自 [providers.yaml](../../configs/providers.yaml)，默认写入服务器的 `~/.config/ora/providers.yaml`。注册时无需密钥。

## 2　选一个模型

### 在线

在 VS Code 的服务器窗口打开 `configs/api_keys.yaml`，把要用的密钥填在引号内，保存后下次调用自动生效。

```yaml
OPENAI_API_KEY: ''
DEEPSEEK_API_KEY: ''
```

`register` 首次生成空文件，重复运行会保留已填内容。Git 忽略这个文件，Mac 上填写的值不会随 `git pull` 同步。读取顺序为环境变量 → 本地文件 → ORA 已保存的密钥。

`dc-deepseek` 选 [DeepSeek Flash](https://api-docs.deepseek.com/zh-cn/guides/vision)，`dc-online` 选 [GPT-6.3 Astra](https://developers.openai.com/api/docs/models/gpt-6.3-astra)。在线测试会把所选图片、指令、历史反馈和识别结果发给对应服务。

### 离线

另开一个服务器终端。第一条脚本安装独立环境并从[魔搭下载 Qwen 权重](https://modelscope.cn/models/Qwen/Qwen3.8-27B-FP8/summary)（约 30.9 GB），只需执行一次。第二条启动服务，保持窗口打开。

```bash
cd /home/ubuntu/LSL/DragonClaw
bash tools/ora/setup_vllm.sh
bash tools/ora/serve_vllm.sh
```

如果已装好 vLLM，只需运行 `bash tools/ora/download_qwen.sh` 补下权重。看到 `Snapshot ready at` 后再启动服务。

- 环境在 `/home/ubuntu/LSL/conda_envs/vllm`，权重在 `/home/ubuntu/LSL/models/Qwen3.8-27B-FP8`。
- [vLLM 双卡部署](https://recipes.vllm.ai/Qwen/Qwen3.8-27B)使用 GPU 0、1，服务地址为 `http://127.0.0.1:18005/v1`。后续 ORA 运动规划可用 GPU 2。
- 遇到 `Address already in use` 时，只需在 [providers.yaml](../../configs/providers.yaml) 修改 `dc-local` 的端口，重跑第 1 步的 `register` 更新 Agent 地址，再运行 `bash tools/ora/serve_vllm.sh`。
- 服务启动后，回到第一个终端选 `dc-local`。即使 `ora providers` 显示未填写 `ORA_DC_LOCAL_API_KEY`，本地服务仍可直接使用。

## 3　看模型选了哪个技能

```bash
"$py" -m dragonclaw.agent propose --provider-profile dc-deepseek --wrist latest
```

`latest` 读取 `data/observations/wrist_*/rgb.png` 中最近的一张，并从同目录的 `state.json` 提取当时的夹爪状态作为反馈。默认任务是“请定位器械 tool2”。模型应返回类似下面的调用。

```json
{"name": "locate", "arguments": {"object_id": "tool2"}}
```

换模型只改 `--provider-profile`。比较结果时，用同一个图片路径代替 `latest`。要拍新图时，按 Step 4 连好 bridge 和 SSH 隧道，再运行 `"$py" -m dragonclaw.skills observe wrist`。

双视角和历史反馈都可选。接好全局相机后，把下例路径换成实际文件。

```bash
"$py" -m dragonclaw.agent propose --provider-profile dc-local \
  --instruction "请定位器械 tool2" \
  --wrist data/wrist.png --global data/global.png \
  --history data/history.json --detections data/detections.json
```

- `--history` 按时间顺序传入反馈，例如 `[{"name":"observe","status":"observed","view":"wrist"}]`。
- `--detections` 预留给模块 A，例如 `{"tool2":{"bbox":[100,80,200,300],"class_id":"03"}}`。
- ORA 的 [工具接口](../../dragonclaw/agent/skills.py) 提供 `observe(view)`、`locate(object_id)`、`grasp(object_id)`、`inspect(view)`、`place(zone)`、`handover()`。夹持段尺寸由服务器提供。执行反馈统一带 `name`、`status` 和该技能的结果字段。

[模型接口](../../dragonclaw/agent/models.py) 使用 ORA 的工具定义。DeepSeek 和 Qwen 走 Chat Completions，GPT-6.3 的函数调用走 [Responses API](https://developers.openai.com/api/docs/guides/reasoning)。Step 6 再接入 ORA Code Mode 执行技能。
