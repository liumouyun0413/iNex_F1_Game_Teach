# 点动节点的运行环境，被 start_tcp_jog.sh / run_offline_check.sh source（与 f1_rokae_teleop/start_teleop.sh 一致）。
# 注意：不要开 set -u，ROS/conda 的 setup 脚本会引用未定义变量。

# ---------------- 可按现场环境修改 ----------------
ROS_SETUP="/opt/ros/jazzy/setup.bash"
INEX_SETUP="${INEX_SETUP:-${HOME}/workspace/inex_ros/install/setup.bash}"   # inex_ros2_interface —— 必需
F1_ROKAE_TELEOP_DIR="${F1_ROKAE_TELEOP_DIR:-${HOME}/f1_rokae_teleop}"       # VR 遥操项目（Placo IK / iNex 接口 / 机器人参数）
IFACE_SETUP_CANDIDATES=(                                                    # interface_20260623（f1_teleop 导入 move/srv 需要）
    "${IFACE_SETUP:-}"
    "${HOME}/interface_20260623/install/setup.bash"
    "${F1_ROKAE_TELEOP_DIR}/interface_20260623/install/setup.bash"
)
CONDA_BASE="${HOME}/miniconda3"
CONDA_ENV="pico4ultra_py312"
# --------------------------------------------------

# ROS + iNex + interface_20260623 + DDS 设置
jog_env_ros() {
    [[ -d "${F1_ROKAE_TELEOP_DIR}/f1_teleop" ]] || { echo "❌ 未找到 ${F1_ROKAE_TELEOP_DIR}/f1_teleop（可用 F1_ROKAE_TELEOP_DIR=... 指定）"; return 1; }
    source "${ROS_SETUP}"
    if [[ -f "${INEX_SETUP}" ]]; then
        source "${INEX_SETUP}"; echo "已 source iNex 工作区: ${INEX_SETUP}"
    else
        echo "❌ 未找到 iNex 工作区 ${INEX_SETUP}（可用 INEX_SETUP=... 指定）"; return 1
    fi
    local f ok=0
    for f in "${IFACE_SETUP_CANDIDATES[@]}"; do
        if [[ -f "$f" ]]; then source "$f"; ok=1; echo "已 source 接口包: $f"; break; fi
    done
    [[ "${ok}" == "1" ]] || { echo "❌ 未找到 interface_20260623 编译产物（可用 IFACE_SETUP=... 指定），f1_teleop 无法导入"; return 1; }
    # 驱动以 root 运行，FastDDS 共享内存跨用户失败 → 统一 Cyclone DDS
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
    export RCUTILS_LOGGING_MAX_SEVERITY=2      # 抑制 DDS type-hash WARN 刷屏
    export F1_ROKAE_TELEOP_DIR
}

# 激活 conda 环境，并清理它对 ROS2 库加载的污染
# （conda 库路径抢先于 /opt/ros/jazzy/lib 时 /inex/* 服务超时、话题收不到）
jog_env_conda() {
    source "${CONDA_BASE}/etc/profile.d/conda.sh"
    conda activate "${CONDA_ENV}" || { echo "❌ conda 环境 ${CONDA_ENV} 激活失败"; return 1; }
    local clean="" d dirs
    IFS=':' read -ra dirs <<< "${LD_LIBRARY_PATH:-}"
    for d in "${dirs[@]}"; do
        case "$d" in
            *miniforge3*|*miniconda3*|*anaconda3*|"${CONDA_PREFIX:-__none__}/lib") ;;
            "") ;;
            *) clean="${clean:+${clean}:}$d" ;;
        esac
    done
    export LD_LIBRARY_PATH="/opt/ros/jazzy/lib:$(dirname "${INEX_SETUP}")/inex_ros2_interface/lib:${clean}"
}
