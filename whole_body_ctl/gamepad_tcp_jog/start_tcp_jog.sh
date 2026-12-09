#!/bin/bash
# ============================================================================
# 珞石 F1 手柄双臂点动一键启动
#   1) 手柄客户端 gamepad_tcp_jog_publisher.py（系统 python3 的 venv + pygame，读手柄 → Twist）
#   2) 服务端     tcp_frame_jog_node.py（VR 遥操的 conda 环境：Placo QP → ServoJ → /inex/servo_cmd）
# 服务端启动时会给双臂上电、切运动档（阻抗/位置，按 f1_teleop.yaml）、进入 ServoJ，并把双臂运动到 home 位
# （tcp_jog_config.yaml 的 server.home_on_start）。
# 日志按时间戳写入 ./log/。
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${SCRIPT_DIR}/log"
TS="$(date +%Y%m%d_%H%M%S)"
mkdir -p "${LOG_DIR}"
find "${LOG_DIR}" -maxdepth 1 -name '*.log' -mtime +7 -delete 2>/dev/null   # 日志只保留 7 天

source "${SCRIPT_DIR}/_jog_env.sh"
GAMEPAD_VENV="${SCRIPT_DIR}/../gamepad_get_send/.venv"
WHEEL_DIR="${SCRIPT_DIR}/../gamepad_get_send/wheels"   # 机器人不通外网：pygame 从随项目带的 wheel 安装
SERVER_ARGS="${SERVER_ARGS:-}"

echo "=== 珞石 F1 手柄双臂点动 启动 (${TS}) ==="

if pgrep -f "tcp_frame_jog_node\.py|gamepad_tcp_jog_publisher\.py" >/dev/null; then
    echo "❌ 点动节点已在运行，请先 ./stop_tcp_jog.sh"; exit 1
fi
if pgrep -f "teleop_f1_hardware\.py|teleop_lxl\.py|all_remote_lxl\.py" >/dev/null; then
    echo "❌ VR 遥操主程序仍在运行，会与本程序争抢 /inex/servo_cmd，请先停掉（f1_rokae_teleop/stop_teleop.sh）"; exit 1
fi
jog_env_ros || exit 1
export PYGAME_HIDE_SUPPORT_PROMPT=1

# 1) 手柄客户端（须在 conda 激活前启动：用系统 python3 才能 import rclpy）
if [[ ! -x "${GAMEPAD_VENV}/bin/python3" ]]; then
    echo "创建手柄 venv: ${GAMEPAD_VENV}"
    /usr/bin/python3 -m venv --system-site-packages "${GAMEPAD_VENV}" || { echo "❌ 创建 venv 失败"; exit 1; }
fi
if ! "${GAMEPAD_VENV}/bin/python3" -c "import pygame" 2>/dev/null; then
    echo "venv 内安装 pygame（${WHEEL_DIR}）..."
    "${GAMEPAD_VENV}/bin/python3" -m pip install -q --no-index --find-links "${WHEEL_DIR}" pygame \
        || { echo "❌ pygame 安装失败：${WHEEL_DIR} 里需要与本机架构/Python 版本匹配的 pygame wheel"; exit 1; }
fi
CLIENT_LOG="${LOG_DIR}/gamepad_tcp_jog_publisher_${TS}.log"
nohup "${GAMEPAD_VENV}/bin/python3" -u "${SCRIPT_DIR}/gamepad_tcp_jog_publisher.py" > "${CLIENT_LOG}" 2>&1 < /dev/null &
echo $! > "${LOG_DIR}/gamepad_tcp_jog_publisher.pid"
ln -sfn "$(basename "${CLIENT_LOG}")" "${LOG_DIR}/gamepad_tcp_jog_publisher.log"

# 2) 服务端（conda 环境）
jog_env_conda || { bash "${SCRIPT_DIR}/stop_tcp_jog.sh" >/dev/null; exit 1; }
SERVER_LOG="${LOG_DIR}/tcp_frame_jog_node_${TS}.log"
cd "${SCRIPT_DIR}"
nohup python -u tcp_frame_jog_node.py ${SERVER_ARGS} > "${SERVER_LOG}" 2>&1 < /dev/null &
SERVER_PID=$!
echo "${SERVER_PID}" > "${LOG_DIR}/tcp_frame_jog_node.pid"
ln -sfn "$(basename "${SERVER_LOG}")" "${LOG_DIR}/tcp_frame_jog_node.log"

# 等服务端就绪（上电 + 运动档 + ServoJ 约 10~30 s）
READY=0
echo -n "等待服务端就绪"
for _ in $(seq 1 90); do
    if grep -q "\[Teleop\] 运行中" "${SERVER_LOG}" 2>/dev/null; then echo " ✅"; READY=1; break; fi
    if ! kill -0 "${SERVER_PID}" 2>/dev/null; then echo " ❌ 服务端已退出"; break; fi
    echo -n "."; sleep 1
done
if [[ "${READY}" != "1" ]]; then
    echo "服务端未就绪，最后 20 行日志："; tail -n 20 "${SERVER_LOG}"
    kill -0 "${SERVER_PID}" 2>/dev/null || { bash "${SCRIPT_DIR}/stop_tcp_jog.sh" >/dev/null; exit 1; }
fi
grep -E "❌|⚠️" "${SERVER_LOG}" | head -n 20     # 启动阶段的告警（如运动档/阻抗被拒）集中显示

echo ""
echo "进程检查："
ps -eo pid,etime,args | grep -E 'tcp_frame_jog_node|gamepad_tcp_jog_publisher' | grep -v grep | cut -c1-160
echo ""
echo "日志：tail -F ${LOG_DIR}/tcp_frame_jog_node.log ${LOG_DIR}/gamepad_tcp_jog_publisher.log"
echo "停止：${SCRIPT_DIR}/stop_tcp_jog.sh"
