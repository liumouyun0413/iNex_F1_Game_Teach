# gamepad_get_send — 手柄数据采集与 ROS2 映射发布模块

## 功能概述

读取 USB 手柄（GameSir / Xbox 等）全量数据，按 YAML 配置映射后通过 ROS2 话题发布。
**本模块现主职是“底盘速度遥控”**（左右摇杆 → `/move/ManualMoveCmd`）：

| 输入源 | 输出话题 | 消息类型 | 触发条件 |
|--------|----------|----------|----------|
| 左右摇杆 | `/move/ManualMoveCmd` | `geometry_msgs/msg/TwistStamped` | 每帧持续发布；**按住 LB/RB 时发零**（摇杆让给 tcp_jog 手臂点动） |
| 按钮 / D-pad / 轴（可选，默认**关闭**） | `/motion_ctl/whole_ctl` | `std_msgs/msg/Int32` | `publisher.enabled=true` 时才转发；生产由 gamepad_pose_ctl 独占该话题 |

> **按键规划（四项目零复用）**：本模块底盘遥控与 [gamepad_tcp_jog](../gamepad_tcp_jog) 共用
> 双摇杆，靠“按住 LB/RB(=tcp_jog 死人开关)即发零、抬起才走底盘”互斥；`/motion_ctl/whole_ctl`
> 的 Int32 全量转发默认关闭（`publisher.enabled: false`），避免与 [gamepad_pose_ctl](../gamepad_pose_ctl)
> 的 A/B/X 一键复位双发布者打架。

---

## 依赖

```bash
pip install pygame pyyaml
# 需已 source ROS2 环境（rclpy, std_msgs, geometry_msgs）
```

---

## 快速启动

```bash
cd src/python/gamepad_get_send

# # 默认写入同目录 gamepad.log（覆盖模式，每次启动清空旧日志）
python3 run_gamepad_get_send.py

# 指定 YAML 配置文件
#python3 run_gamepad_get_send.py --config /path/to/gamepad_config.yaml

# 覆盖手柄设备索引（多手柄时选择第二个）
#python3 run_gamepad_get_send.py --joy-index 1

# 指定日志文件路径
python3 run_gamepad_get_send.py --log /tmp/gamepad.log

# 禁用文件日志（仅终端输出）
python3 run_gamepad_get_send.py --log ''
```

---

## 命令行参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `--config` | 同目录 `gamepad_config.yaml` | YAML 配置文件路径 |
| `--joy-index` | YAML 中 `joystick.device_index` | 覆盖 pygame 手柄设备索引（兜底） |
| `--joy-name` | YAML 中 `joystick.device_name` | 覆盖手柄产品名子串匹配（忽略大小写） |
| `--joy-guid` | YAML 中 `joystick.device_guid` | 覆盖手柄 SDL2 GUID 精确匹配 |
| `--no-on-change` | — | 关闭变化驱动模式，按定时频率持续发布 |
| `--log` | 同目录 `gamepad.log` | 日志文件路径（覆盖模式，设为空字符串禁用） |

---

## 配置文件说明 (`gamepad_config.yaml`)

### 1. 手柄读取参数

```yaml
joystick:
  # ─── 固定匹配（推荐）：避免不同 USB 端口 / 多手柄下 index 抽风 ───
  # 匹配优先级：device_guid（精确） > device_name（子串，忽略大小写） > device_index
  device_name: ""           # 例如 "GameSir-T4"、"Xbox"
  device_guid: ""           # 例如 "030000005e0400008e02000010010000"

  # 兜底：name / guid 都未命中时使用此索引
  device_index: 0
  poll_hz: 100.0            # 轮询频率 Hz
  exit_button: -1           # 退出按键 index（-1 禁用）
```

> **如何查 name / guid？** 启动一次程序，日志里会打印：
> ```
> [GamepadReader] 枚举 #0 name='GameSir-T4' guid='030000005e0400008e02000010010000'
> [GamepadReader] 枚举 #1 name='Xbox Wireless Controller' guid='...'
> ```
> 把想要固定的那一行的 `name` 或 `guid` 拷到 YAML 对应字段即可。
> **name 是子串包含匹配**，填 "GameSir" 就能匹到 "GameSir-T4"、"GameSir-T7" 等。

### 2. 按钮 → Int32 命令码（可选，默认关闭）

> 下方 `button_map` / `hat_map` / `axis_map`（第 2~4 节）仅在 `publisher.enabled: true`
> 时生效。**默认 `enabled: false`** —— 生产环境 `/motion_ctl/whole_ctl` 由
> [gamepad_pose_ctl](../gamepad_pose_ctl) 独占，本模块不再全量转发，避免双发布者冲突。
> 保留映射表仅供需要调试全量转发时打开。

```yaml
publisher:
  enabled: false       # ← 默认关闭 Int32 全量转发（底盘-only）；true 恢复旧调试行为

# GAMESIR SDL2 布局: A=0, B=1, X=2, Y=3, LB=4, RB=5, Back=6, Start=7
button_map:
  0: 1     # A → 命令码 1
  1: 2     # B → 命令码 2
  2: 3     # X → 命令码 3
  # ... 更多按钮自行添加
```

> 运行时按下未映射的按钮，终端会打印其 index，方便补充配置。

### 3. D-pad / Hat → Int32 命令码

```yaml
hat_map:
  0:
    up:    201
    down:  202
    left:  203
    right: 204
```

### 4. 摇杆轴 → Int32 命令码（阈值触发）

```yaml
axis_map:
  0:              # 左摇杆 X
    rest: 0.0     # 静止基准值（扳机常为 -1.0）
    negative: 101 # 向左
    positive: 102 # 向右
```

> **关键**：LT/RT 扳机静止值为 -1.0，必须设 `rest: -1.0`，否则空转时一直误触发。

### 5. 摇杆 → TwistStamped 速度命令（底盘遥控，主职）

```yaml
twist_publisher:
  topic: "/move/ManualMoveCmd"
  frame_id: "base_link"
  publish_on_change: false   # 持续发布（底盘看门狗需连续指令流，勿改 true）
  deadzone: 0.08             # 小于此值视为 0

  # 底盘/手臂摇杆互斥门控：按住 LB(4)/RB(5)（=tcp_jog 死人开关）时底盘强制发零，
  # 摇杆交给 tcp_jog 点动手臂；两键都抬起时摇杆才走底盘。空列表 [] 则不门控。
  gate_buttons: [4, 5]

  scale:               # 比例放大（推满时的最大速度）
    linear_x:  0.3     # m/s 前进/后退
    linear_y: -0.3     # m/s 左右平移
    angular_z: -0.5    # rad/s 转向

  axis_mapping:        # 哪根 axis → Twist 哪个字段（-1 禁用）
    linear_x:  1       # 左摇杆 Y → 前后
    linear_y:  0       # 左摇杆 X → 左右
    angular_z: 3       # 右摇杆 X → 转向

  invert:              # pygame Y轴 上=-1，前进应为正
    linear_x: true
```

---

## 数据流

```
USB 手柄
  │
  ├─ 摇杆轴 ──→ TwistPublisher ──→ TwistStamped ──→ /move/ManualMoveCmd（底盘，主职）
  │               (LB/RB门控 → deadzone → invert → scale)
  │
  └─ 按钮/D-pad ──→ GamepadRemapper ──→ Int32 ──→ /motion_ctl/whole_ctl
                     (button_map/hat_map)   ↑ 默认 publisher.enabled=false 关闭此路
```

---

## 发布策略

- **底盘持续发布**：Twist 默认 `publish_on_change: false`，每帧持续发（底盘看门狗需连续指令流）
- **门控发零**：按住 LB/RB 时底盘发零帧（仍持续发，只是值为零），摇杆让给 tcp_jog 手臂点动
- **Int32 变化驱动**：`publisher.enabled=true` 时，Int32 仅在映射码变化时发布
- **死区处理**：摇杆微小漂移 (< deadzone) 归零，不触发误发布
- **首帧强制发布**：启动后第一帧无条件发送（`_last_vals` 初始化为 nan）

---

## ROS2 话题验证

```bash
# 监听按钮命令
ros2 topic echo /motion_ctl/whole_ctl

# 监听速度命令
ros2 topic echo /move/ManualMoveCmd

# 查看发布频率
ros2 topic hz /move/ManualMoveCmd
```

---

## 日志

程序默认将所有终端输出同步写入 `gamepad.log`（覆盖模式，每次启动清空旧内容），每行带毫秒时间戳：

```
============================================================
  启动时间: 2026-07-20 15:16:43
============================================================
[15:16:43.068] [日志] 已启用文件日志: .../gamepad.log
[15:16:43.128] [GamepadReader] 手柄已连接: GameSir-T4 | 按钮数=10 | 轴数=6
[15:16:44.205] [Bridge] code changed → 3 (button:2) conn=True
```

---

## 文件结构

```
gamepad_get_send/
├── gamepad_config.yaml           # 配置文件（按钮/轴/速度映射）
├── _gamepad_config.py            # YAML 加载器
├── _gamepad_reader.py            # 手柄全量数据读取（热插拔）
├── _gamepad_remapper.py          # 按钮/Hat/轴 → Int32 映射
├── _gamepad_ros_publisher.py     # ROS2 Int32 发布器
├── _gamepad_twist_publisher.py   # ROS2 TwistStamped 发布器
├── run_gamepad_get_send.py       # 主入口（CLI）
└── README.md                     # 本文件
```

---

## 常见问题

### 空转时一直输出固定 code（如 105）

原因：某根轴是 LT/RT 扳机，静止值为 -1.0 而非 0.0。

修复：在 `axis_map` 中为该轴添加 `rest: -1.0`。

### 如何确认手柄轴编号

启动程序后终端每秒打印一次全量数据：
```
[JoyData] 按钮=[0,0,0,...] 轴=[0.0, 0.0, -1.0, 0.0, 0.0, -1.0] Hat=[(0,0)]
```
观察哪些轴 idle 时为 -1.0（扳机）、哪些为 0.0（摇杆），据此调整 `axis_map` 和 `twist_publisher.axis_mapping`。

### 手柄未检测到 / 插不同 USB 口后 index 变化

- 确认 USB 接收器已插入
- 程序会持续探测，遥控器开机后自动连接
- **推荐：在 `gamepad_config.yaml` 里填 `device_name` 或 `device_guid`**，确保无论手柄在哪个 USB 口 / 系统重启后都能固定识别；临时调试可用 `--joy-name` / `--joy-guid` / `--joy-index` 覆盖。
