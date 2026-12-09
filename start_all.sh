#!/usr/bin/env bash
# Foreground supervisor: Ctrl+C stops only children started here.
set -e
ROOT=$(cd "$(dirname "$0")" && pwd)
D=$ROOT/whole_body_ctl/gamepad_tcp_jog
LOG=$ROOT/log/whole_$(date +%Y%m%d_%H%M%S)
mkdir -p "$LOG"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/f1-gamepad-whole-$UID.lock"
flock -n 9 || { echo '全身遥操已启动'; exit 1; }
source "$D/_jog_env.sh"
jog_env_ros
if pgrep -af '([t]eleop_f1_hardware|[t]cp_frame_jog_node|[w]aist_updown_ros2|[w]hole_waist|[w]hole_client|[g]amepad_.*publisher|[r]un_gamepad_get_send)\.py'; then
    echo '已有遥操/腰部执行器；请先用其原入口停止。'; exit 1
fi
mapfile -t pads < <(compgen -G '/dev/input/by-id/*GameSir*-joystick' | grep -v -- '-event-joystick$')
[[ ${#pads[@]} == 1 && -r ${pads[0]} ]] || { echo '需要唯一可读的 GameSir js 设备；请先按 HOME 配对'; exit 1; }
V=${GAMEPAD_VENV:-$D/../gamepad_get_send/.venv}/bin/python3
SDL_VIDEODRIVER=dummy SDL_AUDIODRIVER=dummy SDL_JOYSTICK_DEVICE="${pads[0]}" "$V" -c "import sys; sys.path.insert(0,'$D'); import pygame, whole_client, whole_waist; pygame.init(); j=pygame.joystick.Joystick(0); j.init(); assert j.get_numaxes() >= 6 and j.get_numbuttons() >= 6 and j.get_numhats() >= 1" || exit 1
# Check for competing ROS writers/waist executors, including other hosts.
for topic in /inex/servo_cmd /motion_ctl/gripper/{left,right}; do
    count=$(LC_ALL=C ros2 topic info "$topic" 2>/dev/null | awk '/Publisher count:/ {print $NF}')
    [[ "$count" == 0 ]] || { echo "无法确认唯一发布者: $topic ($count)"; exit 1; }
done
"$V" "$D/chassis_preflight.py"
if ros2 node list 2>/dev/null | grep -qx '/waist_updown_controller'; then echo '腰部执行器已存在'; exit 1; fi
server= waist= client=
cleanup() {
    trap - EXIT INT TERM
    for pid in "$client" "$waist" "$server"; do
        [[ -z "$pid" ]] || { kill -TERM "$pid" 2>/dev/null || :; wait "$pid" 2>/dev/null || :; }
    done
    rm -f "$ROOT/log/whole.pid"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
echo "$$" > "$ROOT/log/whole.pid"
echo "启动将上电并让双臂回 home。日志：$LOG"
(jog_env_conda && exec python -u "$D/tcp_frame_jog_node.py") >"$LOG/arms.log" 2>&1 & server=$!
wait_ready() {
    for ((i=0;i<120;i++)); do
        kill -0 "$1" 2>/dev/null || break
        grep -Fq "$3" "$2" && return 0
        sleep 1
    done
    tail -20 "$2"; return 1
}
wait_ready "$server" "$LOG/arms.log" '[Teleop] 运行中'
"$V" -u "$D/whole_waist.py" >"$LOG/waist.log" 2>&1 & waist=$!
wait_ready "$waist" "$LOG/waist.log" 'Ready: True'
"$V" -u "$D/whole_client.py" >"$LOG/input.log" 2>&1 & client=$!
echo '全身输入已启动；请先松开全部按键，让摇杆回中。Ctrl+C 停止。'
wait -n "$server" "$waist" "$client" || :
echo "子进程退出，停止全身遥操。检查 $LOG"; exit 1