#!/usr/bin/env bash
set -e
ROOT=$(cd "$(dirname "$0")" && pwd)
pid=$(cat "$ROOT/log/whole.pid" 2>/dev/null) || { echo '没有全身遥操 PID'; exit 0; }
[[ $pid =~ ^[0-9]+$ && -r /proc/$pid/cmdline ]] && tr '\0' '\n' <"/proc/$pid/cmdline" | grep -Eq '(^|/)start_all\.sh$' && [[ "$(readlink -f /proc/$pid/fd/9)" == "${XDG_RUNTIME_DIR:-/tmp}/f1-gamepad-whole-$UID.lock" ]] || { echo 'PID 已失效，不发送信号'; exit 1; }
kill -TERM "$pid"