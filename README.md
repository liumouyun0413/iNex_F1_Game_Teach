# iNex F1 Game Teach —— 游戏手柄全身遥操

**2026-12-09 真机验收：** 操作者确认双臂点动、腰部直线上升、A 键复位、底盘运动、夹爪控制均正常。腰部下降已实现，但本次反馈没有单列下降实测。详见[按功能的实现逻辑、数据流图和接口表](docs/dataflow.md)。

用游戏手柄（GameSir，接收器插在 Thor 上）代替 VR PICO 手柄，对 iNex 系统的珞石双臂做末端点动示教。
逆解、下发链路和保护全部复用 VR 遥操项目 `f1_rokae_teleop`（Placo QP → ServoJ 规划器 → `/inex/servo_cmd`），
本项目只把输入从“PICO 手柄位姿”换成“点动速度”，不修改 `f1_rokae_teleop` 的任何文件。

点动坐标系默认是**整机 URDF 的基坐标系 base_link**（≡ iNex `chassis_link`：+X 前、+Y 左、+Z 上）。

## 数据流

### 全身手柄入口（与原双臂入口二选一）

在部署目录执行 `bash start_all.sh`（前台运行），Ctrl+C 或另一个终端 `bash stop_all.sh` 停止。本入口会先给双臂上电并回 home，再初始化腰部；启动前确认实际负载、净空、急停可用，退出 VR、其他遥操及 EC 腰部节点。不要并行启动独立夹爪、底盘或姿态发布器。日志在 `log/whole_时间戳/`。仅双臂仍可用原入口。

| 输入 | 全身模式行为 |
|---|---|
| 按住 LB + 摇杆 / 十字键 | 保留已实测的双臂镜像点动。RB 单按不移动；两个肩键任一按住均禁底盘及腰升降。 |
| 无肩键，十字键上 / 下 | 腰部升 / 降一步；按住不连发，松开**不撤销已发步进**。使用现场 EC 的 distance_m（当前 0.06 m），规划受关节限位约束。仅升降，不控制腰俯仰。 |
| A | 摇杆回中时单次触发珞石双臂复位（pose 1），不改腰和头；B/X/Y 不绑定。 |
| LT / RT | 摇杆回中时按住：双夹爪同步闭合 / 张开；松开停止新增目标，同时按不动。夹爪使用珞石开口度 0 闭、100 开，缺双侧新鲜反馈不动作。 |
| 无肩键，右摇杆上拨 / 下拨 | 先回中松键，再单独上拨超过 80% 请求手动模式；回执成功后须回中才能行驶。下拨超过 80% 发零速并退出底盘使能。不自动恢复导航模式。 |
| 底盘已使能，无肩键，左摇杆 / 右摇杆横向 | 前后、横移 / 转向；满杆 0.3 m/s、0.5 rad/s。退出手臂模式须先回中。 |

底盘启动预检只接受现场已确认的 `robot_server` 发布端 GID，并观察 5 秒；未知端点或已有速度消息均拒绝启动。底盘侧服务重启导致 GID 改变后，须重新核对 DDS 身份再更新，不按发布者数量放行。客户端未使能不发底盘速度；掉线、质心异常、执行器忙或退出时，若已使能则发零并解除。发现非本客户端回读的速度帧会锁止本次手柄底盘控制。该检测不等于底盘硬件独占仲裁，不能阻止其他控制器向底盘发令。

断连或失去状态心跳后必须重新回中、松键。质心 WARN 禁底盘与腰升、允许腰降；STOP 禁底盘与升降。复位仍由原服务端逐步检查质心。软件保护不能代替物理急停。纯输入测试：在 `whole_body_ctl/gamepad_tcp_jog/` 运行 `python3 test_whole_input.py`，不会打开手柄或连接机器人。

```
手柄 ──(pygame)──> gamepad_tcp_jog_publisher.py          客户端：摇杆 → 点动速度
                        │  /motion_ctl/{left,right}_arm/tcp_jog   geometry_msgs/Twist（mm/s、度/s，base_link 系）
                        ▼
                   tcp_frame_jog_node.py                  服务端（= F1RokaeTeleopController 的子类）
                        │  速度积分成末端目标位姿（base_link 系）→ Placo QP IK（整机 URDF）
                        │  → ServoJ 规划器 → 质心保护 / 关节限位 / 地面保护
                        ▼
                   /inex/servo_cmd ──> iNex 驱动 ──> 双臂
```

服务端启动时沿用 VR 遥操的 iNex 准备时序（上电 → 运动档 → 阻抗 → ServoJ），机器人参数（URDF、关节限位、
阻抗刚度、负载/持物、规划器限幅、IK 权重）读 `~/f1_rokae_teleop/f1_teleop/config/f1_teleop.yaml`。
**启动时双臂回 home 位**（`f1_teleop.yaml` 的 `home_pose`，5 s S 曲线，与 VR 遥操启动相同；这段运动不经过质心保护和限位框）。
`tcp_jog_config.yaml` 的 `server.home_on_start: false` 可改成启动时双臂不动。

## 手柄按键（默认）

| 输入 | 作用 |
|---|---|
| LB（按住） | 死人开关：双臂点动使能，双臂关于机体正中面（base_link XZ 面）镜像运动 |
| 左摇杆 上/下 | 双臂末端沿 base_link X 前/后，满杆 60 mm/s |
| 左摇杆 左/右 | 双臂沿 base_link Y 向内合拢/向外张开（右臂按摇杆方向走，左臂镜像） |
| 右摇杆 上/下 | 双臂末端沿 base_link Z 上/下 |
| 右摇杆 左/右 | 绕过 TCP 的 base_link Z 轴转动，满杆 30°/s（右臂 左转/右转，左臂镜像） |
| 十字键 左/右 | 绕 base_link X 轴 横滚（定速 30°/s，左臂镜像） |
| 十字键 上/下 | 绕 base_link Y 轴 俯仰（定速 30°/s，双臂相同） |

镜像由 `tcp_jog_config.yaml` 的 `deadman`（两臂同填 LB）和 `invert_per_arm.left` 决定；
改回 LB 控左臂、RB 控右臂见该文件 `deadman` 段的注释。

松开 LB 即停；客户端异常退出或手柄掉线时，服务端 0.3 s 收不到指令也会停。
摇杆轴号按当前 GameSir 接收器配置；更换手柄后，请逐个方向轻推确认，
方向反了改 `tcp_jog_config.yaml` 的 `invert`。

## 启动 / 停止（在机器人上）

```bash
cd ~/gamepad_rokae_teleop/whole_body_ctl/gamepad_tcp_jog
./start_tcp_jog.sh        # 先停掉 VR 遥操（两者都往 /inex/servo_cmd 发指令，脚本会检查并拒绝）
./stop_tcp_jog.sh         # 服务端收到 TERM 后先 halt、停阻抗会话再退出
tail -F log/tcp_frame_jog_node.log log/gamepad_tcp_jog_publisher.log
```

手柄休眠/关机时接收器的输入设备会消失，客户端会一直等到它出现（按手柄 HOME 键唤醒）。

不用手柄也能测接口（左臂沿 base_link +Z 以 20 mm/s 上移 1 秒）：

```bash
ros2 topic pub -r 20 --times 20 /motion_ctl/left_arm/tcp_jog geometry_msgs/msg/Twist "{linear: {z: 20.0}}"
```

## 配置

| 文件 | 内容 |
|---|---|
| `gamepad_tcp_jog/tcp_jog_config.yaml` | 点动坐标系 `server.jog_frame`（base / tool）、限速、限位框、按键映射、速度、对 f1_teleop.yaml 的按需覆盖 `server.f1_overrides` |
| `gamepad_com_guard/com_guard_config.yaml` | 质心保护盒（iNex `/inex/com_state` + VR 遥操的 WARN/STOP 逻辑），取值与 f1_teleop.yaml 的 com_guard 段相同 |
| `gamepad_pose_ctl/pose_targets.yaml` | 一键姿态（`/motion_ctl/whole_ctl` 命令码 → 关节角）；目前只定义了 1 = VR 遥操的复位位姿 |

注意 `f1_teleop.yaml` 里当前配了双臂各 5 kg 的持物（`inex.held_object`，夹 10 kg 箱时用的）。
不夹箱示教时质心会被这份虚假负载带偏，可在 `server.f1_overrides` 里按该文件注释的例子置空。

## 保护

- 质心保护：WARN 时只放行预测质心仍在锁定盒内或往回收的点动；STOP 时制动并闩锁，
  发一键姿态命令（`ros2 topic pub --once /motion_ctl/whole_ctl std_msgs/msg/Int32 '{data: 1}'`）回到复位位姿后解除。
- 关节限位、地面保护、ServoJ 规划器限速限加速度、ServoJ 看门狗：与 VR 遥操相同。
- 限位框 `server.safety_box_m`：默认只设了中线（左臂 y ≥ 0.03、右臂 y ≤ -0.03），其余方向请按现场补充。
- 碰撞门（cyb `/f1_safety/is_safe`）默认关闭：`server.collision_guard`。

## 离线自检

不连真机、不建 ROS 节点，只在 Placo 模型上逐拍跑服务端的 IK 与下发逻辑：

```bash
./run_offline_check.sh                      # 从 home_pose 起步
./run_offline_check.sh --start-deg <14 个驱动角>
```

2026-11-30 在 ms-thor 上从 home_pose 和当时的停放姿态各跑一遍，全部通过：
base / tool 系 6 个方向正反点动的位移和转角与指令一致（60 mm/s × 1 s → 59.4 mm，30°/s × 1 s → 29.7°，串轴 < 0.1 mm），
另一臂不动，松开后不漂移，起步无跳变，限位框、腰/头反馈同步、一键姿态。

## 已知情况

- 真机通过的是上述五项操作功能，不代表急停、无线失联、倾覆边界或全部碰撞工况已经过现场验收。现场手柄枚举为 11 键 / 6 轴 / 1 个十字键。
- 把手臂推到完全伸直（肘 J4 ≈ 0°，奇异位形）后反向，Placo QP 起初退得很慢：离线自检里约 2~3 s 几乎不动，
  之后恢复到指令速度。示教时尽量不要顶到伸直。
- 到关节限位/可达边界后目标最多领先末端 20 mm（`max_target_lead_mm`），反向时要先退完这段（60 mm/s 时约 0.3 s）。
- 手柄超出遥控距离或没电时，接收器是否立刻上报断开没有验证；这种情况下的兜底是限位框、关节限位和质心保护。

## 目录

| 目录 | 状态 |
|---|---|
| `gamepad_tcp_jog/` | 双臂点动：服务端、手柄客户端、启停脚本、离线自检 |
| `gamepad_com_guard/com_guard_config.yaml` | 服务端的质心保护配置 |
| `gamepad_pose_ctl/pose_executor.py`、`pose_targets.yaml` | 一键姿态执行器，在服务端进程内运行 |
| `gamepad_get_send/_gamepad_reader.py`、`_gamepad_config.py`、`wheels/` | 手柄读取器（客户端用）和离线安装用的 pygame wheel |
| `gamepad_tcp_jog/whole_client.py`、`whole_input.py`、`whole_waist.py` | 全身入口的单手柄客户端、输入仲裁和腰部执行器适配；不要叠加启动旧的独立发布器 |
