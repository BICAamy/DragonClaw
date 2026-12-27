#!/usr/bin/env bash
# 双卡运行本地模型，保留两张相机图片和工具调用。
set -eu
root=$(cd "$(dirname "$0")/../../.." && pwd)
export CUDA_VISIBLE_DEVICES=0,1 HF_HUB_OFFLINE=1
export PATH="$root/conda_envs/vllm/bin:$PATH"

exec "$root/conda_envs/vllm/bin/vllm" serve "$root/models/Qwen3.8-27B-FP8" \
    --host 127.0.0.1 --port 8000 --served-model-name dc-local \
    --tensor-parallel-size 2 --max-model-len 32768 \
    --limit-mm-per-prompt '{"image":2,"video":0}' \
    --enable-auto-tool-choice --tool-call-parser qwen3_coder \
    --reasoning-parser qwen3 --default-chat-template-kwargs '{"enable_thinking":false}'
