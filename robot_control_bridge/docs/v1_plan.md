# WonderMeet 机器人控制桥 v1 实施方案（Mini Hi / HT-004）

> 状态：待评审（v1 草案）  
> 适用：ROS1 Noetic，`/home/hightorque/robot_mqtt_ws`，机型 `Mini Hi_Plus`  
> 协议依据：《WonderMeet 机器人接管控制通道接口文档》v1（`wondermeet.control.v1`）

---

## 0. 结论先行

1. 新增独立 ROS 包 **`robot_control_bridge`**（Python 3.8 + rospy + paho-mqtt 1.6.1），与遥测桥并行运行；遥测桥保持只读、一行不改。
2. 新增 **`cmd_vel_mux`** 节点，让它成为 `/cmd_vel` 与 `/joy_msg` 的**唯一发布者**。现有 `joy_teleop` 只改 `joy.yaml` 两行 `topic_name`，改发 `/cmd_vel_teleop`、`/joy_msg_teleop`。
3. 站立 / 蹲下 / 解锁 / 锁定不碰关节、不进 ExecRemote，全部通过向 `/joy_msg` 注入厂商既有的 **LT+RT 组合键脉冲**实现（实机源码已确认）。
4. 运动只在 `state_info.state == "running"` 时下发；其余状态 `move` 一律丢弃并限频告警。
5. 800 ms 看门狗跑在独立线程（20 Hz 发零速），MQTT 回调只做验签 + 入队，**绝不在回调里阻塞**。
6. 机器人侧不开 HTTP，不新增平台接口；`stop` 不依赖平台补发，纯本地看门狗保证停车。

---

## 1. 已实测的机器人侧事实（方案依据）

| 项 | 实测/源码结论 |
|---|---|
| 运动接口 | `/cmd_vel`（`geometry_msgs/Twist`），订阅者 `/sim2real_master_node` |
| 当前谁在写 | `/joy_teleop` **10 Hz 持续发布**（静止时发零速），不是事件式 |
| sim2real 是否有 cmd_vel 超时 | 源码/二进制中没有找到超时逻辑，**按"无超时、保留上一条"设计**（联调首日必须实测确认） |
| 状态接口 | `/sim2real_state_info`（`sim2real_msg/StateInfo`），**latched、事件式**，只在状态变化时发布；当前 `state:"standby"`、`policy:"amp"` |
| `/fsm_state` | `Int32`，是 FSM 节点类型（当前 5=EXEC_DEFAULT），**不是姿态**，不能当姿态用 |
| 姿态状态串 | `init/standing/standby/running/sitting/pre up/uping/lying/lie down/single trajectory/multiple trajectory/series trajectory/pre policy change/post policy change/low battery` |
| 摇杆符号 | `/joy` 与 `/joy_msg` 中扳机**未按为 +1.0，按下为 -1.0** |
| 状态触发条件 | `DefaultControllerNode::joyCallback` 中所有状态动作都要求 `lt < -0.5 && rt < -0.5` |
| `rb` | `state_=SITTING`，`trajectory_->setSingle(..., "sitdown", 3, ...)`，回调内 `sleep 1500ms`；**每收到一条带 rb 的消息都会触发**，无沿检测 |
| `start` | 若 `state_ != RUNNING`：`state_=STANDING`，`"zero"` 轨迹，`sleep 1500ms`；同样**每条消息都触发** |
| `lb` | 静态 `lastSwitched` 沿检测：RUNNING→STANDING；STANDBY→RUNNING；`sleep 1500ms`。**带 lb 的连续消息每隔一条翻转一次**（见 §3.2） |
| 回调并发 | `sim2real_master` 的 `main.cpp` 用 `ros::AsyncSpinner(4)`，1.5 s 阻塞不会卡住 `/cmd_vel`，但会延迟其他 `joy_msg` 回调 |
| 速度上限（amp.yaml） | `x ∈ [-0.8, 0.8]`（walk 模式 0.4，LT boost 1.5）、`y ∈ [-0.5, 0.5]`、`yaw ∈ [-1.57, 1.57]` rad/s |
| `cmd_vel.linear.z` 语义 | **boost 标志**（LT 加速），不是高度；正常速度发 `1.0` |
| 急停链路 | `/robot_emergency_stop` 只读 `/joy`（LT+RT+Xbox 断电），**不读 `/joy_msg`**；合成 `/joy_msg` 不会触发断电急停 |
| 启动方式 | 两个手工 `roslaunch`：`sim2real_master pi_plus_rknn.launch` + `robot_mqtt_bridge fsm_mqtt.launch`，无 systemd |
| MQTT | Broker `192.168.1.128:1883`，无认证、无 TLS；`paho-mqtt 1.6.1`；Python 3.8.10 |
| 设备号 | 遥测用 `HT-004`（控制桥必须与平台登记一致） |

> 结论：站立/蹲下/解锁/锁定**没有 ROS 服务**，唯一入口是 `/joy_msg`；而 `/joy_msg` 被 `joy_teleop` 以 10 Hz 持续占用，所以必须先做写入者仲裁。

---

## 2. 目标架构

```
                        ┌─────────────────────────────┐
 平台 MQTT QoS1 ───────▶│ control_bridge.py           │
 wondermeet/robot/      │  ├ verifier (HMAC/schema)   │
   <dev>/control        │  ├ command queue (worker)   │
                        │  ├ watchdog thread (20Hz)   │
                        │  └ state machine            │
                        └──────┬──────────────┬───────┘
                               │ /cmd_vel_web │ /joy_msg_web
                               ▼              ▼
                        ┌─────────────────────────────┐
 joy_teleop ───────────▶│ cmd_vel_mux.py              │──▶ /cmd_vel ──▶ sim2real_master
  /cmd_vel_teleop       │  web 优先 / 遥测超时 / 回中  │──▶ /joy_msg ──▶ sim2real_master
  /joy_msg_teleop       └─────────────────────────────┘
                        ▲
 /sim2real_state_info ──┘（control_bridge 缓存，用于状态校验）

 fsm_mqtt_bridge（遥测，只读，不改）
```

进程/节点清单：

| 名称 | 类型 | 作用 |
|---|---|---|
| `fsm_mqtt_bridge` | 现有节点 | 遥测，只读，不动 |
| `control_bridge` | 新增 Python 节点 | MQTT 控制通道 + 协议校验 + 状态机 + 看门狗 |
| `cmd_vel_mux` | 新增 Python 节点 | `/cmd_vel`、`/joy_msg` 唯一写入者 |
| `joy_teleop` | 现有节点 | 仅改 yaml 两个话题名，逻辑不变 |

---

## 3. 关键设计决策

### D1：为什么必须加 mux，而不是让控制桥直接写 `/cmd_vel`

`joy_teleop` 以 10 Hz 持续发 `/cmd_vel`（静止时是零速）。控制桥若直接写 `/cmd_vel`，两条流会互相覆盖，机器人会以 10 Hz 抖动前进/停顿。因此：

- `joy.yaml` 改两行（改完 `roslaunch` 重启即生效，无需编译）：
  - `walk.topic_name: cmd_vel` → `/cmd_vel_teleop`
  - `mode_change.topic_name: /joy_msg` → `/joy_msg_teleop`
- `cmd_vel_mux` 独占发布 `/cmd_vel` 与 `/joy_msg`，按"web 优先 + 超时回退"仲裁。
- 启动时 mux 通过 ROS master 的 `getSystemState()` 检查 `/cmd_vel`、`/joy_msg` 的 publisher 列表；若发现除自己以外的发布者，**拒绝进入 web 模式并告警**（防止 yaml 没改/旧 launch 残留导致双写）。

改前备份：`joy.yaml.bak.wondermeet`。回滚 = 还原 yaml + 重启 joy_teleop。

### D2：状态脉冲的精确形状（易踩坑，必须照做）

`lb` 的沿检测写法是：

```cpp
if (msg->lb && !lastSwitched) { lastSwitched = true; ...toggle... }
else { lastSwitched = false; }
```

因此：

- **`lb` 必须发 2 条**（间隔约 60 ms，`lt=rt=-1`、`lb=1`）：第 1 条翻转/清标志，第 2 条补一次，保证任何初始标志下"一次脉冲恰好一次切换"。
- **`start` / `rb` 只能发 1 条**：厂商代码每条消息都触发并 sleep 1500 ms，发两条会执行两次。
- 脉冲期间 mux 必须**屏蔽 teleop 的 `/joy_msg`**，否则中间插入一条 `lb=0` 的遥测消息会重置 `lastSwitched`，导致多翻一次（RUNNING↔STANDBY 来回切）。
- 脉冲后等待 **1.8 s**（1.5 s sleep + 余量）再读 `state_info`；不通过则"仅当状态仍是前置态"才重试一次，避免状态已变但 latched 缓存滞后造成反向切换。

### D3：状态动作串行 + 结果校验

- 全局只有一个 worker 线程处理 `move`/`state`；`state` 在处理期间置 `state_busy`，期间收到的 `move` 直接丢弃（不排队，避免恢复后执行过期动作）。
- 校验依据：缓存 `/sim2real_state_info` 最新值（latched，启动即有），以**字符串**为准，不用 `/fsm_state`。
- `state` 执行前先发 ≥100 ms 零速并等一帧发布完成，再打脉冲（满足"先停再执行"）。

### D4：运动门控

- 仅当缓存状态为 `running` 时把 `move` 转成 Twist 下发；`standby/standing/init/sitting/lying/...` 一律丢弃并限频告警。
- 不自动解锁：`move` 永不隐式触发 `unlock`，平台必须先发 `state=unlock`。
- `lock` 后立即停止下发（Twist 归零），并保持丢弃 `move`。

### D5：会话活跃窗口

- 收到**任意一条验签通过**的 `move/state/stop` 即进入 ACTIVE，记录 `session_id` 与 `sequence`。
- ACTIVE 期间以 20 Hz 向 `/cmd_vel_web` 发当前速度（无 move 或过期则发零速）。这既满足 800 ms 看门狗，也作为 mux 的"web 优先"信号。
- 连续 **3.0 s** 没有新的有效 `move/state` → 退出 ACTIVE（发 200 ms 零速后停发），mux 500 ms 内回退到 teleop。
- 新 `session_id` 到达：重置序号、清空 `state_busy`、按新会话处理；旧会话的 `move/state` 丢弃，旧会话 `stop` 仍执行。

### D6：`stop` 最高优先级

- `stop` 在 **MQTT 回调线程内**立即置 `stop_event`、清空目标速度（不排队、不等待 worker）。
- 20 Hz 线程看到 `stop_event` 立即发零速，持续 200 ms 后退出 ACTIVE；不做序号过滤、幂等、`expires_at` 过期也执行。
- `stop` 中止正在进行的 `state` 校验流程（脉冲已发给厂商后无法撤回，属厂商限制，见 §10-R2）。

### D7：速度默认值（平台只发 `speed:"default"`）

| 方向 | 线/角速度 | 说明 |
|---|---|---|
| forward | `linear.x = +0.35` | < walk 上限 0.4 |
| backward | `linear.x = -0.25` | |
| left | `linear.y = +0.20` | |
| right | `linear.y = -0.20` | |
| turn_left | `angular.z = +0.60` | |
| turn_right | `angular.z = -0.60` | |
| 全部 | `linear.z = 1.0` | 正常速度，不触发 LT boost |

全部写进 yaml，可现场标定；不做数值调速。

### D8：时钟与 TTL

- `deadline = min(接收本地时间 + 协议 TTL, expires_at)`；`move/state` 超过 deadline 丢弃，`stop` 不校验。
- 启动时检查 NTP（`timedatectl show -p NTPSynchronized`）；未同步则告警。
- 运行期用 `收到时间 - issued_at` 估计钟差，超过 ±0.4 s 限频告警（move TTL 只有 0.8 s，钟差过大会导致全部丢弃）。

### D9：fail-closed

- 无 token（<32 字符）→ 进程拒绝启动，退出码非 0。
- 验签失败 / schema / brand / model / device_number 不符 → 丢弃 + 限频告警（≤1 条/秒，不打印 payload 全文）。
- 机器人不向 `.../control` 发布任何消息。

---

## 4. 报文处理流水线

```
MQTT on_message(topic, raw)
  ├─ topic 必须严格等于 <prefix>/<device>/control，payload ≤ 16 KB
  ├─ json.loads(envelope) → payload 必须是 str
  ├─ HMAC-SHA256(payload.encode('utf-8'), key) == signature（compare_digest）
  ├─ json.loads(payload) → schema/brand/model/device_number 校验
  ├─ command 字段类型/取值校验（action 白名单、方向白名单、speed=="default"、互斥字段）
  ├─ stop → 立即置停（回调线程内）
  └─ move/state → queue.put_nowait（满则丢最旧，move 过期无意义）
worker:
  ├─ 会话/序号过滤（move/state：seq <= last_seq 丢弃；新 session 重置）
  ├─ TTL 校验
  ├─ move → 门控 → 更新目标速度
  └─ state → 零速 → 脉冲 → 等待 1.8s → 校验 → 重试 0/1 次
```

不做：不解析不认识字段、不执行除三类 action 外任何东西、不向控制话题回包。

---

## 5. 状态映射表

> **2026-12-04 修正**：下表 `stand` 行原先写的是"`running` 时先发 `lb`×2 退出行走再 `start`"，
> 实机验证不成立——机器人蹲着时同样处于 `EXEC_DEFAULT`（被 `/fsm_state` 兜底成 `running`），
> 发 `lb` 完全无反应。实测：**起身只认 `start`**；`lb` 只在站直时切换 `running↔standby`。
> 当前实现：状态可信且已站立/运行 → 幂等返回；否则一律 `start`。详见 `dance1.md` §9。

| 平台 `state` | 前置状态（`state_info`） | 动作 | 期望结果 | 备注 |
|---|---|---|---|---|
| `stand` | 可信且 `standing`/`standby`/`running` | 无 | 不变 | 幂等成功 |
| `stand` | 其余（含状态不可信、`init`、`sitting`） | 零速 → `start` × 1 | `standing` / `standby` | 蹲着→站起实测有效（膝盖 1.55→0.02 rad） |
| `crouch` | 任意 | 零速 → `rb` × 1 | `sitting` | 厂商会从当前姿态直接坐下，必须先零速 |
| `unlock` | `standby` | `lb` × 2 | `running` | 只有 STANDBY 能进 RUNNING |
| `unlock` | `running` | 无 | `running` | 幂等成功 |
| `unlock` | 其它 | 拒绝 | 不变 | 记录日志，需先 `stand` |
| `lock` | `running` | 零速 → `lb` × 2 | `standing` / `standby` | 退出行走 |
| `lock` | 其它 | 无 | 不变 | 幂等成功 |
| `stop` | 任意 | 无脉冲，零速 200 ms | 不变 | 不改变姿态 |

> 表中"期望结果"以 `state_info.state` 字符串校验；`standing`→`standby` 是否自动发生未确认（见 §10-Q1），校验时两者都接受。

---

## 6. 安全设计

### 6.1 三层停车

1. **桥内看门狗**（主）：独立线程 20 Hz；最后一条有效 `move` 超过 800 ms → 零速。与 MQTT 回调解耦。
2. **mux 输入超时**（备）：web 消息静默 >500 ms → 发一次零速、退出 web 模式、teleop 需回中 300 ms 才恢复。
3. **物理急停**（最终）：`/robot_emergency_stop` 与硬件急停原样保留，本方案不触碰。

### 6.2 唯一写入者

- `/cmd_vel`、`/joy_msg` 正常运行时仅 mux 一个 publisher。
- mux 启动自检：通过 master 查询两个话题的 publisher 列表，发现第三方 → 告警并禁止 web 模式。
- 控制桥只写 `/cmd_vel_web`、`/joy_msg_web`，不直接写运动话题。

### 6.3 失联/异常矩阵

| 故障 | 期望行为 | 机制 |
|---|---|---|
| 拔网线 / Broker 断 | ≤800 ms 停车 | 桥内看门狗 |
| 关浏览器/平台不发指令 | ≤800 ms 停车；3 s 后交还手柄 | 看门狗 + 活跃窗口 |
| `kill` 控制桥 | ≤500 ms 停车；手柄回中后可用 | mux 500 ms 静默检测 + 回中解锁 |
| `kill` mux | 手柄可用；respawn 后恢复 mux | roslaunch `respawn="true"`；残余风险见 R1 |
| 控制桥启动 | 静止 | 不进 ACTIVE，不发任何速度 |
| QoS1 重复 | 不重复执行 | sequence 去重；`stop` 幂等 |
| 坏签名 | 丢弃 + 告警 | 验签失败直接 return |
| 旧会话 move | 丢弃 | session 比对 |
| 新会话 | 立即切换 | 重置 seq/状态 |

### 6.4 残余风险

- **R1（必须写进验收说明）**：`sim2real_master` 未发现 `cmd_vel` 超时。若 mux 在"正在行走"瞬间被 `SIGKILL`，`/cmd_vel` 可能保留最后一条非零值直到 mux 被 respawn（约 1 s）。缓解：mux 极简无状态 + respawn + 物理急停；根治需厂商在控制器内加 300 ms 指令超时（建议提给 sim2real 维护方）。
- **R2**：`start`/`rb` 在厂商回调里 `sleep 1500 ms`，期间不能被打断。控制桥在打脉冲前已零速，且站立/坐下是低速轨迹，`stop` 不会造成行走；但无法做到"脉冲中途撤销"。
- **R3**：`lb` 的静态标志是进程级全局，若手柄与 Web 同时对 `/joy_msg` 施压会互相干扰——由 mux 串行化消除。

---

## 7. 配置样例（`config/control_bridge.yaml`）

```yaml
device_number: HT-004
brand: hightorque
model: "Mini Hi_Plus"
topic_prefix: wondermeet/robot

mqtt:
  host: 192.168.1.128
  port: 1883
  keepalive: 30
  tls: false
  # username/password 走环境变量，不落盘
  username_env: WONDERMEET_MQTT_USERNAME
  password_env: WONDERMEET_MQTT_PASSWORD

token_file: ~/.config/wondermeet/bridge_token   # 与遥测同一 token，600 权限
token_env: WONDERMEET_BRIDGE_TOKEN

speeds:            # m/s, rad/s；平台只发 default，不改这里
  forward: 0.35
  backward: 0.25
  strafe: 0.20
  turn: 0.60
  boost_z: 1.0

timeouts:
  move_ttl_ms: 800
  state_ttl_ms: 30000
  stop_ttl_ms: 5000
  session_idle_s: 3.0
  state_settle_s: 1.8
  state_verify_retries: 1
  watchdog_hz: 50
  publish_hz: 20
  clock_skew_warn_s: 0.4
```

---

## 8. 代码结构与工作量

```
src/robot_control_bridge/
├── package.xml
├── CMakeLists.txt
├── config/control_bridge.yaml
├── launch/control_bridge.launch      # cmd_vel_mux + control_bridge
├── scripts/
│   ├── control_bridge.py             # ~650 行：MQTT/验签/路由/看门狗/状态机
│   ├── cmd_vel_mux.py                # ~220 行：仲裁 + 单写入者自检
│   └── pulse.py                      # Joy 脉冲构造（可单测）
├── test/test_protocol.py             # ~250 行：验签/TTL/序号/会话/方向/非法字段
└── docs/v1_plan.md
```

改动现有文件仅一处：`/home/hightorque/sim2real/src/sim2real_master/joy.yaml` 两行 `topic_name`（先备份）。

预计 2–3 人日（含单测与文档），实机联调另计 1–2 天。

---

## 9. 联调与验收

### 9.1 启动顺序

1. `roslaunch sim2real_master pi_plus_rknn.launch`（机器人栈，含改过 yaml 的 joy_teleop）
2. `roslaunch robot_mqtt_bridge fsm_mqtt.launch`（遥测）
3. `roslaunch robot_control_bridge control_bridge.launch`（mux + 控制桥）

### 9.2 静态检查（不上电/不动机器人）

- 桥启动后 `/cmd_vel` publisher 只有 mux；`/joy_msg` publisher 只有 mux。
- 发一条伪造签名报文 → 丢弃 + 告警；发一条设备号不符报文 → 丢弃。
- 发 `move` 但机器人 `standby` → 不下发速度。
- 发 `stop` 未接管 → 200 ms 零速覆盖手柄。

### 9.3 实机验收（对照协议 15 条）

| # | 用例 | 期望 |
|---|---|---|
| 1 | W/A/S/D/Q/E | 方向正确，速度符合配置 |
| 2 | 松手 | ≤800 ms 停 |
| 3 | 不接管按方向键 | 机器人不动（且 `/cmd_vel` 无 web 消息） |
| 4 | 第二人接管 | 平台 409（平台侧） |
| 5 | 租约过期 | 平台清会话；机器人 ≤800 ms 停 |
| 6 | 关浏览器 | ≤800 ms 停 |
| 7 | 拔网线 | ≤800 ms 停 |
| 8 | `kill -9` 控制桥 | ≤500 ms 停；重启后静止 |
| 9 | Broker 断/恢复 | 停；恢复后不自动运动（需新指令） |
| 10 | QoS1 重复投递 | 不重复动作（seq 去重） |
| 11 | 坏签名 | 丢弃 + 告警 |
| 12 | 过期 move | 丢弃 |
| 13 | 四个状态 | 先停再执行；非法转移不动作 |
| 14 | `lock` 后 move | 拒绝，保持锁定 |
| 15 | 急停 | 立即停；物理急停独立可用 |

### 9.4 首日必须确认的厂家行为（影响映射表）

- **Q1**：`RUNNING --lb--> STANDING` 之后，`STANDING` 是否自动回到 `STANDBY`？若不自动，`lock`→`unlock` 循环需要额外一步（可能需要 `start` 再落地）——这是本方案唯一可能返工的点。
- **Q2**：`start` 在 `standby` 下的实际位移/耗时（是否只是原地起立）。
- **Q3**：`/cmd_vel` 静默后是否保留最后速度（R1 的前提）。
- **Q4**：`crouch` 从 `running` 直接触发的实际轨迹是否安全（是否应先 `lock`）。
- **Q5**：`state_info` 各状态串的完整集合（`pre up`、`uping` 等是否会出现）。
- **Q6**：NTP 是否同步；Broker/交换机时延（move 只有 800 ms TTL）。

---

## 10. v1 明确不做

- 不做数值调速（平台只发 `default`）。
- 不开 HTTP、不改平台代码、不改遥测报文 schema。
- 不做多会话/排队；同一时刻只有一个 web 会话。
- 不做关节级控制、不进 `ExecRemote`、不做 waypoint/语音。
- 不自动解锁、不自动站立；`move` 永不隐式改姿态。
- 不把控制逻辑塞进 `fsm_mqtt_bridge`。

---

## 11. 需要拍板的三件事

1. 同意改 `joy.yaml` 两行 topic 名 + 新增 mux（这是"唯一写入者"的最低成本实现）。
2. 同意状态动作走 `/joy_msg` 组合键脉冲，且 `lock/unlock` 以 `standby↔running` 为语义。
3. 同意 v1 速度默认值（0.35 / 0.25 / 0.20 / 0.60），联调时按实机标定微调。---

## 12. 官方 `/joy` 规范与本实现的对应（2026-11-30 补）

厂商给的官方输入定义是 `sensor_msgs/Joy`（`/joy`）的 axes/buttons；本机 `joy_teleop` 把它翻译成 `/cmd_vel` + `/joy_msg`，`sim2real_master` 只消费后两者。本实现**不发 `/joy`**（该话题是 `humanoid_driver` 的输出，且被断电急停节点订阅），只在 `joy_teleop` 的下游等价物上写：

| 官方输入 | 语义 | 本实现 |
|---|---|---|
| axes[1] 前推 / 后拉 | 前进 / 后退 | `/cmd_vel.linear.x = ±speed_{forward,backward}` |
| axes[0] 左推 / 右推 | 左横移 / 右横移 | `linear.y = ±speed_strafe` |
| axes[3] 左推 / 右推 | 左转 / 右转 | `angular.z = ±speed_turn` |
| axes[2] = -1 | LT | `joy_msg.lt = -1`（组合键用） |
| axes[5] = -1 | RT | `joy_msg.rt = -1`（组合键用） |
| buttons[7] START | 站立 | `{lt:-1, rt:-1, start:1}` ×1 |
| buttons[5] RB | 蹲下 | `{lt:-1, rt:-1, rb:1}` ×1 |
| buttons[4] LB | 解锁/锁定 | `{lt:-1, rt:-1, lb:1}` ×2 |
| 松开 | 停止 | 20 Hz 看门狗持续补零；`stop` 后 0.2s 强制零速 |

说明：`cmd_vel.linear.z` 仍固定 `1.0`（正常速度，boost 标志位），与官方「不调速」一致；速度值来自 `config/control_bridge.yaml`，联调时标定。

## 13. 当前落地状态（2026-11-30 15:55）

- 代码：`scripts/control_protocol.py`、`scripts/control_bridge.py`、`scripts/cmd_vel_mux.py` 完成。
- 包描述/配置/启动：`package.xml`、`CMakeLists.txt`、`config/control_bridge.yaml`、`launch/*.launch` 完成。
- 测试：`test/test_protocol.py` 24 条全部通过；`tools/{connectivity_check,ros_check,fake_platform}.py` 完成。
- 已验证（不动机器人）：MQTT QoS1 订阅、ROS 话题归属、桥 dry-run 全链路（验签/会话/序号/TTL/stop/状态门控）、仲裁器 dry-run 转发。
- 未做：`joy.yaml` 未改（`/cmd_vel_teleop`、`/joy_msg_teleop` 仍无发布者）；未向生产 control 话题发布；未发任何真实速度/脉冲。
- 现场问题：15:48 机器人重启，遥测桥未起；`/sim2real_state_info` 重启后无发布，桥 `state=None`，`move` 被拒（安全侧表现正确）。
## 14. 动作指令 dance-1（2026-12-01 补）

平台 capabilities 里的 `actions: [{"id":"dance-1","label":"跳舞1"}]` 和手柄
`LT+RT+十字键上` 都落到同一个 `control_bridge.run_action("dance-1")`：

- 协议层新增 `action` 指令（`action_id` 白名单只有 `dance-1`，TTL 10s，
  与其他 action 互斥的 direction/state 一律拒绝）；
- 执行体=厂商内置 `byd_bb`（`motion/BB_kangrao.rknn`，`loop: false`，
  `back_to_walk: true`），控制器侧只注入一条 `/joy_msg_web`：
  `lt=-1, rt=-1, dpad_vertical=+1`（逆向 `DefaultControllerNode::joyCallback`
  得到的等价条件，见 `docs/dance1.md` §1）；
- 单次执行靠动作锁 + `cmd_vel_mux` 丢弃手柄直送的同一组合键帧
  （mux 订阅 `/control_bridge/status` 心跳，桥挂掉自动 fail-open）；
- 动作中 `move`/`state` 忽略并记录，`stop` 抢占（但厂商舞步不可中止，
  这是 v1 已知限制，见 `docs/dance1.md` §6）。

完整接口表（需求第 7 节）、验收记录（第 9 节）、部署说明见 `docs/dance1.md`。

### 14.1 现场部署（2026-12-01 16:19）

`setsid nohup roslaunch robot_bringup control.launch`（`output_enabled=true`、`dry_run=false`），
`/cmd_vel_mux` + `/control_bridge` 已用新代码常驻；`/control_bridge/status` 带 `action`/`joy`
字段、每 ~1.9s 心跳，MQTT 订阅 `wondermeet/robot/HT-004/control`。
联调探针：向 `/joy_msg_teleop` 注入一帧 `lt+rt+dpu`，mux 打出
`suppressed teleop lt+rt+dpu (owned by control_bridge)`、桥打出
`joy combo ... detected -> action dance-1` 后因 `state='init'` 被状态机拒绝，
`/joy_msg` 上无组合帧、机器人未动。
部署陷阱（已修）：catkin 生成的 `devel/lib/<pkg>/<mod>.py` 是 relay，被 import 时是空壳，
脚本必须先 `sys.path.insert(0, dirname(abspath(__file__)))`，详见 `docs/dance1.md` §7.2。
