#!/usr/bin/env bash
# 双卡运行本地模型，保留两张相机图片和工具调用。
set -eu
cd "$(dirname "$0")/../.."
root=$(cd .. && pwd)
export CUDA_VISIBLE_DEVICES=0,1 HF_HUB_OFFLINE=1
export PATH="$root/conda_envs/vllm/bin:$PATH"

# 和 Agent 共用 dc-local 的端口。
port=$(python - <<'PY'
from urllib.parse import urlsplit
import yaml

with open("configs/providers.yaml") as f:
    print(urlsplit(yaml.safe_load(f)["dc-local"]["endpoint"]).port)
PY
)

exec "$root/conda_envs/vllm/bin/vllm" serve "$root/models/Qwen3.8-27B-FP8" \
    --host 127.0.0.1 --port "$port" --served-model-name dc-local \
    --tensor-parallel-size 2 --max-model-len 32768 \
    --limit-mm-per-prompt '{"image":2,"video":0}' \
    --enable-auto-tool-choice --tool-call-parser qwen3_coder \
    --reasoning-parser qwen3 --default-chat-template-kwargs '{"enable_thinking":false}'
