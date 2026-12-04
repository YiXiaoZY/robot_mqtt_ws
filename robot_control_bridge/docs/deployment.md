# 机器人侧控制桥 部署教程（v1）

适用：高擎 Mini Hi / Mini Pi（本机实测 Mini Hi_Plus），ROS1 Noetic。
目标：让 WonderMeet 平台通过 MQTT 接管机器人：**运动（六向）+ 停车 + 四个姿态动作（站立/解锁/锁定/蹲下）**。

> 本教程按"**改造最小、可回滚**"的原则编排：只改 `joy.yaml` 两行话题名，其余全部是新增进程；
> 原有遥测桥 `robot_mqtt_bridge` 一行不动。任何一步出问题都能按第 9 节在 1 分钟内回滚。

---

## 1. 架构与进程

```text
平台 ──MQTT(QoS1, HMAC)──> control_bridge.py ──> /cmd_vel_web、/joy_msg_web
                                                      │
手柄 ──> joy_teleop ──> /cmd_vel_teleop、/joy_msg_teleop
                                                      │
                                                cmd_vel_mux.py（唯一写入者）
                                                      │
                                          /cmd_vel、/joy_msg
                                                      │
                                            sim2real_master_node（步态/状态机）
```

| 进程 | 作用 | 是否新装 |
|---|---|---|
| `robot_mqtt_bridge.py` | 只读遥测上行（平台靠它判断在线） | 原有，**不改** |
| `control_bridge.py` | 收 MQTT 控制、验签、TTL、看门狗、状态映射 | 新增 |
| `cmd_vel_mux.py` | 手柄 / Web 二选一，保证单一写入者 | 新增 |
| `joy_teleop.py` | 手柄 → `/cmd_vel_teleop`、`/joy_msg_teleop` | 原有，仅改输出话题名 |

**关键点**：平台在接管前会检查遥测是否在线（5 秒内有 `.../state`），所以**遥测桥必须和控制桥同时运行**。

---

## 2. 前置检查

```bash
source /opt/ros/noetic/setup.bash
source /home/hightorque/robot_mqtt_ws/devel/setup.bash
source /home/hightorque/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/hightorque/robot_mqtt_ws/src   # 见下方说明
```

> ⚠️ 顺序很重要：`sim2real/install/setup.bash` 会**覆盖** `ROS_PACKAGE_PATH`，
> 所以要在它之后把工作区 `src` 追加回去，否则 `rosrun/roslaunch` 找不到 `robot_control_bridge`。

逐项确认：

```bash
# 1) ROS master 在跑
rostopic list | head

# 2) 步态节点在跑，且能收到状态
rostopic echo -n1 /sim2real_state_info | grep state

# 3) 遥测桥在跑（平台在线判断依赖它）
rosnode list | grep fsm_mqtt_bridge

# 4) token 文件存在（与遥测共用，>=32 字符，权限 600）
ls -l ~/.config/wondermeet/bridge_token

# 5) Broker 可达
timeout 3 bash -c 'cat < /dev/null > /dev/tcp/192.168.1.128/1883' && echo mqtt ok

# 6) paho-mqtt 已安装（1.6.1 实测可用）
python3 -c "import paho.mqtt.client as m; print(m.__file__)"
```

平台侧还需确认（由平台运维操作，机器人侧只需知道）：

- `.env` 里 `WONDERMEET_CONTROL_ENABLED=1`，且后端已重启；
- 设备在平台登记为 `real`、`online`；
- `GET /api/v1/robots/{id}/control` 返回 `enabled=true`、`channel_connected=true`。

---

## 3. 安装

### 3.1 拷贝/放置软件包

```text
/home/hightorque/robot_mqtt_ws/src/robot_control_bridge/
├── CMakeLists.txt
├── package.xml
├── config/control_bridge.yaml
├── launch/control_bridge.launch
├── launch/cmd_vel_mux.launch
├── scripts/
│   ├── control_protocol.py     # 纯函数：验签、校验、方向映射、脉冲形状
│   ├── control_bridge.py       # 控制桥主节点
│   └── cmd_vel_mux.py          # 仲裁器
├── test/test_protocol.py       # 24 条单测
├── tools/                      # 运维工具（见第 7 节）
└── docs/
```

### 3.2 赋可执行权限

```bash
cd /home/hightorque/robot_mqtt_ws/src/robot_control_bridge
chmod +x scripts/*.py tools/*.py
```

### 3.3 编译（可选，但推荐）

只编译本包，不动其它包：

```bash
cd /home/hightorque/robot_mqtt_ws
source /opt/ros/noetic/setup.bash
catkin_make --only-pkg-with-deps robot_control_bridge
source devel/setup.bash
rospack profile          # 刷新包索引，否则 roslaunch 可能报"找不到 launch 文件"
```

> 如果工作区是 `catkin build` 建的，把上面命令换成 `catkin build robot_control_bridge`；
> 两种构建系统不能混用（会提示 "previously built by catkin_make"）。

**不编译也能跑**：直接 `python3 scripts/control_bridge.py ...` 即可（见第 6 节 B 方案），
只是不能用 `roslaunch/rosrun`。

### 3.4 跑单测

```bash
cd /home/hightorque/robot_mqtt_ws/src/robot_control_bridge
PYTHONPATH=scripts python3 -m unittest discover -s test -v
# 期望：Ran 24 tests ... OK
```

---

## 4. 配置

### 4.1 `config/control_bridge.yaml`

```yaml
device_number: "HT-004"          # 必须与平台登记一致，大小写敏感
brand: "hightorque"
model: "Mini Hi_Plus"            # 平台登记的型号
schema: "wondermeet.control.v1"
topic_prefix: "wondermeet/robot"

dry_run: true                    # 首次部署保持 true，只验签不动作

mqtt:
  host: "192.168.1.128"
  port: 1883
  keepalive: 30
  tls: false

speeds:                          # 平台 speed 恒为 "default"，这里映射成本机速度
  forward: 0.35
  backward: 0.35
  strafe: 0.45
  turn: 1.20
  boost_z: 1.0

timeouts:
  move_ttl_ms: 800
  state_ttl_ms: 30000
  stop_ttl_ms: 5000
  session_idle_s: 3.0
  state_settle_s: 1.8
  state_verify_retries: 1
  publish_hz: 20
  clock_skew_warn_s: 1.0
```

### 4.2 ⚠️ 速度必须高于步态死区（本机实测）

amp 步态对**过小的速度指令不响应**，看起来就像"通信没通"：

| 通道 | 实测死区 | 建议值 | 说明 |
|---|---|---|---|
| `linear.x` 前进/后退 | ≈0.30 m/s | 0.35 | 0.20 完全不走，0.30 勉强 |
| `linear.y` 横移 | ≈0.30 m/s | 0.45 | 上限 0.5 |
| `angular.z` 转向 | ≈0.85 rad/s | 1.20 | 上限 1.57；0.60 几乎不转 |

换算：转向 1.20 rad/s ≈ 69°/s，按 1 秒约转 70°，现场注意留空间。
如果现场要更慢，只能在**机器人本机**把这个值调低到死区之上，不要改协议。

### 4.3 第一次上线：先 dry-run

把 `dry_run` 保持 `true`，此时桥只做"验签 → 校验 → 打日志"，**不会向任何运动话题发布**。
确认报文正常后（第 7 节），再改成 `false`。

---

## 5. 切换写入者（唯一需要改动原有配置的一步）

### 5.1 备份

```bash
cd /home/hightorque/sim2real/src/sim2real_master
cp -a joy.yaml joy.yaml.bak.$(date +%Y%m%d-%H%M%S)
```

### 5.2 改两行

`joy.yaml`：把 `joy_teleop` 的输出改到"待仲裁"话题，避免和 Web 抢 `/cmd_vel`。

> ⚠️ **必须同时改两份，否则重启后失效**：`pi_plus_rknn.launch` 里用的是
> `$(find sim2real_master)/joy.yaml`，而本机 `sim2real_master` 是从
> `install/share/sim2real_master` 解析的。只改 `src/` 那份，重启后
> `joy_teleop` 又会直连 `/cmd_vel`（2026-12-01 冷启动实测踩到）。
>
> ```bash
> cd /home/hightorque/sim2real
> cp -a install/share/sim2real_master/joy.yaml install/share/sim2real_master/joy.yaml.bak.$(date +%Y%m%d-%H%M%S)
> cp -a src/sim2real_master/joy.yaml install/share/sim2real_master/joy.yaml
> ```
>
> 更稳妥的做法是启动时显式指定配置：
> `roslaunch sim2real_master pi_plus_rknn.launch` 目前不转发 `teleop_config`，
> 需要改 launch 才能做到；在那之前以"两份同步"为准。

```yaml
# 第 5 行附近
walk:
  topic_name: /cmd_vel_teleop        # 原为 cmd_vel

# 第 24 行附近
mode_change:
  topic_name: /joy_msg_teleop        # 原为 /joy_msg
```

### 5.3 让配置生效（必须重启 joy_teleop）

`joy_teleop.py` 在启动时一次性读取 `teleop` 参数，**改 yaml 不会热生效**：

```bash
source /opt/ros/noetic/setup.bash
rosparam load /home/hightorque/sim2real/src/sim2real_master/joy.yaml
rosnode kill /joy_teleop
# joy_teleop.launch 没配 respawn，需要手工起回（原启动终端里也可以直接重启 launch）
rosrun joy_teleop joy_teleop.py
```

验证：

```bash
rostopic info /cmd_vel_teleop | head -3    # Publisher 应为 /joy_teleop
rostopic info /joy_msg_teleop | head -3    # 同上
```

> 这一步之后手柄**不再直接**驱动机器人，而是经仲裁器转发 —— 手柄依然可用，
> 只是 Web 接管期间优先级更高，Web 静默 0.5 秒后自动把手柄放回来。

---

## 6. 启动顺序

> **一键方式**：四个子步骤已封装成 `robot_bringup` 包，推荐优先使用：
> 底座由系统自启，默认只补遥测 + 仲裁器 + 控制桥，并自动等底座就绪。
>
> ```bash
> roslaunch robot_bringup robot_bringup.launch
> ```
>
> 详见 `src/robot_bringup/docs/README.md`。下文的分步方式用于排障。
>
> **换到另一台同型号机器人**时，先看 `src/robot_bringup/docs/porting.md`
> （预检脚本 + 打包脚本 + 逐机参数 + systemd 单元），不必按本文从头做一遍。

按顺序起，每步确认无报错再下一步。日志统一重定向到 `/tmp`，便于排障。

```bash
source /opt/ros/noetic/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/hightorque/robot_mqtt_ws/src
```

### A. 编译过的标准方式

```bash
# 1) 仲裁器（生产模式：真正写 /cmd_vel、/joy_msg）
roslaunch robot_control_bridge cmd_vel_mux.launch output_enabled:=true

# 2) 控制桥（先 dry_run=true 验证，确认后改 false 或传参）
roslaunch robot_control_bridge control_bridge.launch dry_run:=false
```

### B. 不编译、直接跑脚本（本机当前采用）

```bash
cd /home/hightorque/robot_mqtt_ws/src/robot_control_bridge
source /opt/ros/noetic/setup.bash
source /home/hightorque/sim2real/install/setup.bash

# 1) 仲裁器
setsid nohup python3 -u scripts/cmd_vel_mux.py \
  __name:=cmd_vel_mux _output_enabled:=true > /tmp/mux.out 2>&1 &

# 2) 控制桥
setsid nohup python3 -u scripts/control_bridge.py \
  __name:=control_bridge _dry_run:=false > /tmp/control_bridge.out 2>&1 &
```

> 直接跑脚本时用的是**代码里的默认参数**（已与 yaml 对齐），
> 需要临时改速度可加 `_speeds/turn:=1.2` 这类私参。

### 启动顺序为什么是"先 mux 后桥"

mux 起来后会检查 `/cmd_vel` 的 publisher 是否唯一；如果此时旧 `joy_teleop` 还直连 `/cmd_vel`，
mux 会打印 `single-writer violation` 并**暂时禁用 Web**，之后每 5 秒自动复检、违规消失自动恢复。

---

## 7. 验证

### 7.1 只读自检（推荐每次部署都跑）

```bash
cd /home/hightorque/robot_mqtt_ws/src/robot_control_bridge

# ROS 侧：话题 pub/sub、消息可导入、token 存在
python3 tools/ros_check.py

# MQTT 侧：只订阅、不发布，12 秒内看平台是否在发
python3 tools/connectivity_check.py --duration 12
```

### 7.2 看桥的状态

```bash
rostopic echo -n1 /control_bridge/status
# {"active":false,"dry_run":false,"mqtt":true,"seq":1,"session":"...","state":"standby"}
```

| 字段 | 含义 |
|---|---|
| `mqtt` | MQTT 是否连上（断线自动重连） |
| `state` | 机器人状态（来自 `/sim2real_state_info`） |
| `active` | 当前是否有控制权（收到 move 后为 true） |
| `seq` | 最近处理的序号 |

### 7.3 抓平台报文（排障神器）

```bash
python3 tools/mqtt_monitor.py --duration 60
# 16:57:08.912 move  seq=142 direction=turn_start ...
# 16:57:09.101 stop  seq=143
```

只读，不发布任何消息。

### 7.4 方向自检（会动机器人，需有人看护）

```bash
python3 tools/direction_test.py --duration 0.6
```

会先发解锁脉冲（`LT+RT+LB`），等状态变成 `running`，再按
`backward → left → right → turn_left → turn_right` 各发 0.6 秒，最后回零。

### 7.5 平台侧联调

1. Web 控制台"开始接管"；
2. `GET /api/v1/robots/{id}/control` 确认 `enabled/channel_connected/online` 都为 true；
3. 点"站立" → 机器人从蹲姿/初始态起身，状态应变为 `standby`；
4. 点"解锁" → 状态变 `running`（等价手柄 `LT+RT+LB`）；
5. 按住 W/A/S/D/Q/E → 对应运动；松手 800ms 内停住；
6. 点"锁定" → 回到 `standby`；点"蹲下" → 回到 `crouch`。

---

## 8. 故障排查

| 症状 | 可能原因 | 处理 |
|---|---|---|
| 桥日志完全没有报文 | MQTT 没连上 / 平台控制开关没开 / 设备不在线 | 看 `/control_bridge/status` 的 `mqtt`；平台 `WONDERMEET_CONTROL_ENABLED=1`；遥测桥是否在跑 |
| `online` 但收不到消息 | **client_id 冲突**：dry-run 与生产实例同 id 互踢，被踢方 `is_connected()` 仍为 true | 已修：生产用 `<device>-control`、dry-run 用 `<device>-control-dryrun`；确认没有重复实例 |
| Web 按键没反应，手柄正常 | mux 的 `conflict` 被置位后曾长期不恢复（旧版本） | 已修：每 5 秒自动复检；日志出现 `web control takes over` 才算接管成功 |
| 有 move 但机器人几乎不动 | **速度在步态死区**（最易误判为通信问题） | 见 4.2；`turn` 提到 1.2、`strafe` 提到 0.45 |
| `move ignored, robot state='standby' (need running)` | 没解锁 | 先发 `unlock`（平台"解锁"或 `LT+RT+LB`） |
| `stand rejected in transient state 'init'` | 旧版本拒绝冷启动 `init` | 已修：`init` 与蹲姿都允许 stand |
| `state=None`，stand 被拒 | `/sim2real_state_info` 没有消息（latched，只在变化时发） | 确认 `sim2real_master_node` 在跑；重启一次姿态（站/蹲）触发状态发布 |
| `bad signature` 计数上升 | token 与平台不一致 | 核对平台端该型号 token 与本机 `~/.config/wondermeet/bridge_token` |
| `expired move` | 平台与本机时钟差超过 TTL | 开 NTP；桥已按"本地接收时间 + TTL 与 `expires_at` 取更早者"兜底 |
| `stale move seq=... dropped` | QoS1 重复投递 | 正常，忽略 |
| 脉冲发了但状态没变 | 固件 `lastSwitched` 静态标志 | `unlock/lock` 必须发 **2 条**（已内置）；`stand/crouch` 只发 1 条 |
| 重启后桥没起来 | 手工启动，无 systemd | 见第 11 节"开机自启" |

---

## 9. 回滚（1 分钟内）

```bash
# 1) 停掉新增进程（注意：不要用 pkill -f 匹配脚本名，会连当前 shell 一起杀）
rosnode kill /control_bridge 2>/dev/null
rosnode kill /cmd_vel_mux 2>/dev/null

# 2) 还原 joy.yaml
cd /home/hightorque/sim2real/src/sim2real_master
cp -a joy.yaml.bak.<时间戳> joy.yaml
rosparam load joy.yaml
rosnode kill /joy_teleop
rosrun joy_teleop joy_teleop.py
```

还原后手柄直连 `/cmd_vel`、`/joy_msg`，行为与部署前完全一致。
遥测桥全程未改动，平台仍能看到设备在线（只是控制会失败，属预期）。

---

## 10. 验收清单

| # | 场景 | 期望 |
|---|---|---|
| 1 | 平台按住 W | 前进；松开 800ms 内停住 |
| 2 | 按住 S/A/D/Q/E | 后退/横移/转向正确 |
| 3 | 不接管直接按键 | 平台拒绝，机器人不动 |
| 4 | 第二人接管 | 409，第一人继续有效 |
| 5 | 租约过期（15s 不心跳） | 平台补发 stop；机器人最迟 800ms 停 |
| 6 | 关闭浏览器 | 平台发 stop，机器人停 |
| 7 | 拔网线 | 800ms 内停住 |
| 8 | 杀控制桥进程 | 停住；重启后保持静止，不恢复上一条指令 |
| 9 | 断 Broker | 停住；恢复后不自动恢复运动 |
| 10 | 重复 QoS1 报文 | 不重复动作；stop 幂等 |
| 11 | 改坏签名 | 丢弃并告警，不动作 |
| 12 | 过期 move | 丢弃，不动作 |
| 13 | 四个状态 | 先停车再执行；非法转移保持安全 |
| 14 | 锁定状态按 W | 拒绝移动并保持锁定 |
| 15 | 平台急停 | 立即停车；物理急停仍独立有效 |

---

## 11. 开机自启（当前方案）

现场用的是 **用户级 systemd**（`~/.config/systemd/user/`，`loginctl enable-linger hightorque` 保证不登录也起）。
仓库里有现成文件：[`systemd/robot-telemetry.service`](../../robot_bringup/systemd/robot-telemetry.service)、
[`systemd/robot-control-bridge.service`](../../robot_bringup/systemd/robot-control-bridge.service)。

| unit | 起什么 | 重启策略 | 备注 |
|---|---|---|---|
| `robot-telemetry.service` | `roslaunch robot_mqtt_bridge fsm_mqtt.launch` | `Restart=always`，5s | 开机时**由它负责拉起 rosmaster**（11311） |
| `robot-control-bridge.service` | `roslaunch robot_bringup control.launch output_enabled:=true dry_run:=false` | `Restart=on-failure`，20s，5 分钟最多 3 次 | `ExecStartPre` 等 master（≤180s）+ `roslaunch --wait` |

安装：

```bash
mkdir -p ~/.config/systemd/user
cp ~/robot_mqtt_ws/src/robot_bringup/systemd/robot-*.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now robot-telemetry.service robot-control-bridge.service
loginctl enable-linger "$USER"      # 不登录也自启
```

### 11.1 开机抢 11311 的坑（2026-12-04 实测）

两个 unit 都在开机后几秒启动，如果**都**用普通 `roslaunch`，它们会各自检查 master：
那一刻 master 还没就绪，于是两边都 `auto-starting new master`，后到的那个直接

```
ERROR: Unable to start XML-RPC server, port 11311 is already in use
[master] killing on exit
```

并以 exit 1 退出。控制 unit 是 `Restart=no` 时就会一直 `failed`——表现就是
**平台显示在线、网页里接管/按键都没反应**，而遥测一切正常。

修复的两层：

1. `roslaunch --wait`：只加入已存在的 master，绝不自己再起一个；
2. `ExecStartPre`：轮询 `rosnode list` 直到 master 就绪（最多 180s），超时才失败。

加上 `After=robot-telemetry.service` + `Wants=`，开机顺序确定为「遥测（起 master）→ 控制（加入）」。
重启策略也从 `Restart=no` 改成 `Restart=on-failure`（20s，5 分钟 3 次）：
重启本身不会让机器人动——桥起来是零速、无会话，平台必须重新接管才会下发指令。

自检：

```bash
systemctl --user is-active robot-telemetry.service robot-control-bridge.service
rosnode list | grep -E "fsm_mqtt_bridge|cmd_vel_mux|control_bridge"
rostopic echo -n1 /control_bridge/status     # state:"running" + state_source:"fsm"
```

---

## 12. 已知限制

1. **依赖固件行为**：站立/蹲下/解锁/锁定只能通过合成 `sim2real_msg/Joy`（`/joy_msg`）实现，
   依赖 `libsim2real_arm_lib.so` 里 `joyCallback` 的按键语义。固件升级可能失效，
   `state_adapter` 是唯一需要改的模块；长期应与厂商推动正式服务接口。
2. **不碰 `/joy`**：原始手柄话题连着 `humanoid_driver` 的 IMU 补偿和断电急停，桥只发 `/joy_msg`。
3. **无 ACK**：v1 协议单向，平台靠遥测状态间接判断执行结果。
4. **软件急停 ≠ 物理急停**：现场硬件急停和安全距离必须保留。
5. **速度死区**：见 4.2，换步态/换策略后需要重新实测。

---

## 13. 常用命令速查

```bash
# 环境
source /opt/ros/noetic/setup.bash
source /home/hightorque/robot_mqtt_ws/devel/setup.bash
source /home/hightorque/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/hightorque/robot_mqtt_ws/src

# 状态
rostopic echo -n1 /sim2real_state_info
rostopic echo -n1 /control_bridge/status
rostopic info /cmd_vel          # publisher 必须只有 /cmd_vel_mux

# 日志
tail -f /tmp/control_bridge.out
tail -f /tmp/mux.out

# 工具
python3 tools/ros_check.py
python3 tools/connectivity_check.py --duration 12
python3 tools/mqtt_monitor.py --duration 60
python3 tools/direction_test.py --duration 0.6
```
