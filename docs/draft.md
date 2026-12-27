## 连接服务器
```bash
bash tools/ora/connect.sh
```

## 设置服务器的临时环境变量
```bash
export CUDA_VISIBLE_DEVICES=0
py=../ora-runtime/ORA/.venv/bin/python
```

## bridge连接
```bash
cd ~/Documents/DragonClaw
conda activate robot
sudo "$(command -v python)" -m dragonclaw.robot.bridge
```

## 登记桌面
```bash
py=../ora-runtime/ORA/.venv/bin/python
"$py" -m dragonclaw.skills table
```
