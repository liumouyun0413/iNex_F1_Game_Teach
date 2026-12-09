#!/bin/bash
# 点动服务端离线自检（不连真机、不建 ROS 节点，只跑 Placo 模型）。参数原样传给 offline_check.py，例如：
#   ./run_offline_check.sh
#   ./run_offline_check.sh --start-deg 113.9,55.7,-117.3,97.7,-26.1,2.1,23.4,-97.9,46.1,98.8,79.9,36.9,7.9,-31.3
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/_jog_env.sh"
jog_env_ros || exit 1
jog_env_conda || exit 1
cd "${SCRIPT_DIR}"
exec python -u offline_check.py "$@"
