#!/usr/bin/env bash
# 只下载权重。此版本的 66 个分片与 Hugging Face 的 c3a462c 一致。
set -eu
root=$(cd "$(dirname "$0")/../../.." && pwd)
uv tool run --python "$root/conda_envs/vllm/bin/python" \
    --index-url https://pypi.tuna.tsinghua.edu.cn/simple --from modelscope-hub==0.7.3 \
    ms-hub download Qwen/Qwen3.8-27B-FP8 \
    --revision 0f041045fbc7b695ead32dd984e0b4d387b49611 \
    --local-dir "$root/models/Qwen3.8-27B-FP8" --max-workers 4
