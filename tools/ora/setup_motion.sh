#!/usr/bin/env bash
# 在服务器上为 ORA 的两个 worker 分别建环境。支持从 Mac 上传 cuRobo 的 Git 对象包。
set -eu
cd "$(dirname "$0")/../.."
runtime="$(cd ../ora-runtime && pwd)"
ora="$runtime/ORA"
host="$ora/.venv/bin/python"
src="$runtime/curobo"
revision=$(cat tools/ora/curobo.commit)
pack="data/ora/curobo-$(echo "$revision" | cut -c1-8).pack"
export UV_HTTP_TIMEOUT=600 UV_HTTP_RETRIES=5

echo "1/3 生成 E05-Pro 模型并注册 ORA 接口"
"$host" -m dragonclaw.robot.ora_model --ora "$ora"

echo "2/3 安装 CPU 轨迹定时环境"
timing="$runtime/motion-timing"
if [ ! -x "$timing/bin/python" ]; then
    uv venv --python "$host" "$timing"
fi
"$host" -c 'import runpy, sys; print(*runpy.run_path(sys.argv[1])["PINS"], sep="\n")' \
    "$ora/ora/environment/planners/timing/requirements.py" > "$timing/requirements.txt"
uv pip install --python "$timing/bin/python" -r "$timing/requirements.txt"

echo "3/3 安装 GPU 运动规划环境"
if [ ! -e "$src/.git/HEAD" ] || ! git -C "$src" rev-parse --verify -q HEAD >/dev/null; then
    git init -q "$src"
    if [ -f "$pack" ]; then
        git -C "$src" index-pack --stdin < "$pack"
        echo "$revision" > "$src/.git/shallow"
    else
        git -C "$src" -c http.version=HTTP/1.1 fetch --no-tags --depth=1 \
            https://github.com/NVlabs/curobo.git "$revision"
    fi
    git -C "$src" checkout --detach "$revision"
fi
if [ "$(git -C "$src" rev-parse HEAD)" != "$revision" ]; then
    echo "已有 $src 的版本与 ORA 要求的 $revision 不同" >&2
    exit 1
fi
gpu="$runtime/motion-gpu"
if [ ! -x "$gpu/bin/python" ]; then
    uv venv --python "$host" "$gpu"
fi
uv pip install --python "$gpu/bin/python" --torch-backend=cu128 \
    'torch==2.7.1' 'warp-lang==1.19.0' 'numpy==1.26.4' -e "$src[cu12]"
"$gpu/bin/python" -c 'import torch, curobo.runtime; print("GPU", torch.cuda.get_device_name(0))'
echo "规划环境已安装"
