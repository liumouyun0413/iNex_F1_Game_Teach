#!/bin/bash
# 停止珞石 F1 手柄双臂点动（手柄客户端 + 服务端）。
# 服务端收到 SIGTERM 后先 /inex/halt 平滑制动、停阻抗会话再退出，所以先 TERM 并等待，最后才 KILL。
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${SCRIPT_DIR}/log"

echo "=== 停止 珞石 F1 手柄双臂点动 ==="
pkill -TERM -f "gamepad_tcp_jog_publisher.py" 2>/dev/null    # 先停输入

_wait_exit() { for _ in $(seq 1 "$1"); do pgrep -f "tcp_frame_jog_node.py" >/dev/null || return 0; sleep 0.5; done; return 1; }
pkill -TERM -f "tcp_frame_jog_node.py" 2>/dev/null
_wait_exit 30 || { pkill -INT -f "tcp_frame_jog_node.py" 2>/dev/null; _wait_exit 10; } \
    || echo "⚠️ 服务端未在 20 s 内退出，强制结束（可能未执行 halt/停阻抗会话）"
pkill -9 -f "tcp_frame_jog_node.py" 2>/dev/null
pkill -9 -f "gamepad_tcp_jog_publisher.py" 2>/dev/null
rm -f "${LOG_DIR}/tcp_frame_jog_node.pid" "${LOG_DIR}/gamepad_tcp_jog_publisher.pid"

sleep 0.5
if pgrep -af "tcp_frame_jog_node.py|gamepad_tcp_jog_publisher.py"; then
    echo "⚠️ 仍有残留进程，请再执行一次"
else
    echo "✅ 已全部停止"
fi
