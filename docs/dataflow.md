# 从 GameSir 输入到 F1 执行器

全身模式有三个长驻进程：**一个客户端读手柄，一个服务端独占双臂 ServoJ，一个 EC 执行器控制躯干**。底盘和夹爪由客户端走各自的 ROS 接口，不经过手臂 IK。A 键没有第二套 ServoJ 发布器。

```mermaid
flowchart TD
  USB[GameSir USB 接收器] --> SDL[pygame / SDL → GamepadReader]
  SDL --> R[WholeClient → Router.sample：同一帧输入仲裁]
  R -->|LB + 摇杆或十字键| J[左右 tcp_jog · Twist]
  J --> V[速度积分 → base_link 虚拟目标 → Placo 全身模型 QP]
  V --> P[ServoJPlanner → 限速限加速度]
  P --> S[/inex/servo_cmd · 双臂]
  R -->|A 上升沿 · Int32 1| A[PoseExecutor：从实测关节角做 S 曲线]
  A --> S
  R -->|十字键上下 · Bool| W[GuardedWaist → 现场 EC 腰部逆解]
  W --> M[/inex/move_to · body 分区 PTP]
  R -->|LT 或 RT| G[左右 GripperCommand → iNex 夹爪]
  R -->|右杆上拨使能 · 模式 1 回执| B[底盘速度映射 → TwistStamped]
  B --> C[/move/ManualMoveCmd → 底盘]
  JS[/inex/joint_states] --> V
  JS --> A
  JS --> W
  GS[双夹爪 JointState] --> G
  COM[/inex/com_state + /inex/tcp_pose] --> GUARD[双臂服务端 CoM 判定]
  GUARD -->|com_guard_state| R
  GUARD --> W
  W -->|waist_activity| R
  A -->|arm_activity| R
  R -->|input_alive| W
```

## 1. 谁启动、谁停车

[启动脚本](../start_all.sh)先获取单实例锁、检查冲突进程、用 SDL 实读唯一 GameSir 设备，再检查双臂/夹爪发布者、底盘端点和 EC 是否已有实例。通过后依次启动双臂服务端（conda，**上电并回 home**）、腰部执行器（系统环境），两者就绪后才启动手柄客户端（pygame venv）。任一子进程退出，主管脚本依次关闭输入、腰部、双臂；[停止脚本](../stop_all.sh)通知主管进程，不按名字杀全机进程。home 是启动动作，不是 A 键复位；启动回位发生在质心保护建立前。

## 2. 一次采样如何决定动作

[读取器](../whole_body_ctl/gamepad_get_send/_gamepad_reader.py)提供带时间戳的按钮、6 轴、十字键和连接状态。[WholeClient](../whole_body_ctl/gamepad_tcp_jog/whole_client.py)在同一拍处理底盘模式和反馈，再交给 [Router](../whole_body_ctl/gamepad_tcp_jog/whole_input.py)。采样超过 0.2 秒、输入无效、执行器忙或活动心跳过期时，不沿用旧运动输入。重连须先松键回中。LB/RB 屏蔽底盘摇杆及腰部帽键；仅 LB 打开双臂点动。复位、腰部和夹爪各自要求摇杆回中。

## 3. 五条执行链

| 功能 | 指令与单位 | 执行、反馈与停止行为 |
|---|---|---|
| 双臂点动 | LB + 输入 → `/motion_ctl/{left,right}_arm/tcp_jog`，`Twist`；**mm/s、度/s**，不是常见的 m/s、rad/s | [映射器](../whole_body_ctl/gamepad_tcp_jog/gamepad_tcp_jog_publisher.py)按死区、主轴锁定及每臂反向配置生成镜像速度。[控制器](../whole_body_ctl/gamepad_tcp_jog/_jog_controller.py)在默认 `base_link` 系积分出虚拟手柄位姿，限制目标领先量和工作空间，再复用 Placo QP 得到双臂关节目标；规划器平滑后由 iNex ServoJ 以度下发。`/inex/joint_states` 为弧度，腰/头在点动会话前同步到全身模型。松开 LB 显式送零，断流超过 0.3 秒结束会话。 |
| 腰部升降 | 无肩键，十字键上/下的单次按下 → `/control/waist/updown`，`Bool`：真=上、假=下 | [腰部适配器](../whole_body_ctl/gamepad_tcp_jog/whole_waist.py)复用现场 EC：从五个躯干关节的反馈解出保持末段朝向的竖直位移终点，前三轴求逆解、后两轴保持，按限位缩短或拒绝步长；通过 `/inex/move_to` 发 body 分区 JOINT PTP。现场标称步长 0.06 m；这是**竖直终点 + 关节插值**，不是沿途严格笛卡尔直线伺服。松开不撤销已发步进。输入心跳、关节反馈或 CoM 不再允许时请求取消进行中的动作。 |
| 一键复位 | A 上升沿 → `/motion_ctl/whole_ctl`，`Int32(data=1)` | 同一双臂服务端内的 [PoseExecutor](../whole_body_ctl/gamepad_pose_ctl/pose_executor.py)加载[目标角](../whole_body_ctl/gamepad_pose_ctl/pose_targets.yaml)，挂起点动，以实测双臂角为起点，检查目标关节限位，按 S 曲线发送 14 轴目标并逐步检查质心。结束后同步 Placo 和规划器，再恢复点动；不改腰和头。 |
| 双夹爪 | LT=闭、RT=开 → `/motion_ctl/gripper/{left,right}`，`GripperCommand`：0 闭、100 开 | 订阅每侧对应的 `/state`（`JointState.position[0]`）。双侧反馈都新鲜才点动；换向从实测开口度起步，按配置速率累加，目标限制在实测值 ±3 个百分点和 0～100 范围内。松开或双扳机同时按停止新增目标，不是切断夹持力。初始化仍由双臂服务端负责。 |
| 底盘 | 松键回中后，单独右杆上拨请求 `/move/SetControlMode` 模式 1；成功并重新回中后，左杆 Y/X→前后/横移，右杆 X→转向 | `/move/ManualMoveCmd` 使用 `TwistStamped`、`frame_id=base_link`，满杆 0.3 m/s、0.5 rad/s。未使能不发速度；右杆下拨解除，已使能时发零。掉线、心跳失效、执行器忙、质心非 OK 或正常退出时也解除。**不自动切回导航**。[端点预检](../whole_body_ctl/gamepad_tcp_jog/chassis_preflight.py)核对已确认的现场 GID，并观察 5 秒无速度流；使能时再次核对发布者。运行时对不上本机已发送速度帧的回读会锁止本次手柄底盘控制。它不能阻止其他控制器发令，不是硬件独占锁。 |

## 4. 保护与反馈闭环

- **质心权威源只有一个。** 服务端使用 iNex 质心位置和 TCP 高度区间，依据[配置](../whole_body_ctl/gamepad_com_guard/com_guard_config.yaml)发布 `/gamepad/com_guard_state`。WARN 禁底盘与腰升、可腰降；双臂只放行保护允许的恢复动作。STOP 对双臂制动并闩锁，禁止底盘和腰部；A 键走受保护的复位流程，不是强制解除保护。UNKNOWN 不允许以旧状态继续操作。
- **活动状态与保护状态不同。** `/gamepad/arm_activity`、`/gamepad/waist_activity` 是执行器是否就绪的心跳，防止姿态或腰步进期间抢占输入；`/gamepad/input_alive` 告诉腰部执行器手柄采样是否仍新鲜。三者不代替真实关节或质心反馈。
- **边界。** 当前碰撞门默认关闭；双臂中线限位框不是完整碰撞检测。持物质量、地面和底盘工况变更后不能直接沿用旧质心标定；远端速度源、无线失联、突然断电等都不能靠“发一帧零速度”保证物理停车。

## 5. 克隆后还需什么

本仓库是已验收的**手柄控制层**，不是机器人镜像。现场 `f1_rokae_teleop` 提供 VR 控制器基类、整机 URDF、机器人参数和 EC 腰部执行器；iNex 驱动、底盘服务、ROS 2 Jazzy、接口 overlay、Placo conda 环境也必须存在。[_jog_env.sh](../whole_body_ctl/gamepad_tcp_jog/_jog_env.sh)管理路径；完整入口要求预先建好开启系统 site-packages 的 Python 3.12 venv，安装 pygame（附 Thor aarch64 离线 wheel）。不能为安装依赖直接运行会给真机上电的启动脚本。

现场 `robot_server` 重启后 DDS GID 可能改变，须重新只读核对参与者身份后再更新预检，不要改成“有一个发布者即通过”。新机器先运行[纯输入测试](../whole_body_ctl/gamepad_tcp_jog/test_whole_input.py)、[内存 ROS 输出测试](../whole_body_ctl/gamepad_tcp_jog/test_whole_outputs.py)和[假硬件 Placo 自检](../whole_body_ctl/gamepad_tcp_jog/run_offline_check.sh)，不要用物理运动试探接口。上述五项功能的实机结论来自操作者 2026-12-09 的反馈，不代表所有异常分支均已实测。