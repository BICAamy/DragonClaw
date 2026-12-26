#!/usr/bin/env bash
# 在 Mac 打开服务器终端，当前会话内的技能通过 SSH 访问 Mac。
socket="/home/ubuntu/.ssh/dragonclaw-$$-$RANDOM.sock"
exec ssh -t -o ExitOnForwardFailure=yes -R "$socket:127.0.0.1:11005" 5090 "
    trap 'rm -f -- $socket' EXIT
    cd /home/ubuntu/LSL/DragonClaw || exit 1
    export DRAGONCLAW_SOCKET='$socket'
    bash -i
"
