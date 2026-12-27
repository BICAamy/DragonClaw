#!/usr/bin/env bash
# 在 DragonClaw 同级目录创建独立环境，下载 Qwen 权重。
set -eu
root=$(cd "$(dirname "$0")/../../.." && pwd)
env_dir="$root/conda_envs/vllm"
if [ ! -x "$env_dir/bin/python" ]; then
    conda create -y -p "$env_dir" python=3.12
fi

export UV_HTTP_TIMEOUT=600 UV_HTTP_RETRIES=5 HF_HUB_DOWNLOAD_TIMEOUT=600
echo "1/2 安装 vLLM 0.36.0 和 CUDA 13.0 依赖"
# Linux 的 PyPI 版 torch 已包含 CUDA 依赖。cu130 专用源缺少所需的音频和视觉包。
unset UV_TORCH_BACKEND
uv pip install --python "$env_dir/bin/python" \
    --index-url https://pypi.tuna.tsinghua.edu.cn/simple 'vllm==0.36.0'

echo "2/2 下载 Qwen3.8-27B-FP8 权重"
"$env_dir/bin/python" - "$root/models/Qwen3.8-27B-FP8" <<'PY'
import sys
from huggingface_hub import snapshot_download

path = snapshot_download(
    "Qwen/Qwen3.8-27B-FP8",
    revision="c3a462cc3d38cf351f3b26cbd763469eeb74ef81",
    local_dir=sys.argv[1],
    max_workers=4,
)
print("Qwen 权重已下载到", path)
PY
