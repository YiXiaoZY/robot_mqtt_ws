# dance-1（跳舞1）：控制器侧实现说明与接口表

需求来源：平台侧需求文档《跳舞1 + 手柄组合键接入（机器人侧）》。
本文回填需求第 7 节接口表、第 9 节验收记录，并写明部署与残余风险。

代码位置：`robot_mqtt_ws/src/robot_control_bridge/`

| 文件 | 作用 |
| --- | --- |
| `scripts/control_protocol.py` | `action` 指令校验、动作白名单、TTL、组合键判定、注入字段 |
| `scripts/joy_combo.py` | 组合键边沿检测 + 去抖（纯逻辑，可单测） |
| `scripts/control_bridge.py` | `run_action()`、动作线程、状态反射、`/joy` 订阅 |
| `scripts/cmd_vel_mux.py` | 组合键唯一触发源：桥活着时丢弃手柄直送的 `lt+rt+dpu` 帧 |
| `test/test_action.py` | 20 条动作/组合键单测 |
| `tools/dance_smoke.py` | 干跑联调脚本（dry_run 强制、统计发布次数、`--force-running` 伪造状态门控） |

---

## 1. dance-1 到底是什么（逆向结论）

`dance-1` 映射到厂商内置动作 **`byd_bb`**（`action_library/policy/byd_bb`）：

- `param.yaml`：`type: policy_change_config`、`remark: fantastic baby`、
  `back_to_walk: true`、`back_to_zero: true`、`loop: false`
- `byd_bb.yaml`：`policy_name: motion/BB_kangrao.rknn`、`algorithm: bydmmc`、`dofs: 22`、`motion_len: 1000.2`
- 启动日志：`Action audio loaded: byd_bb -> /home/hightorque/audio/BB_kangrao.wav`
  （动作执行时会同时播放音乐）
- 现场配置 `robot_config/pi_plus-S-12L8A0G2H0W/custom_action.yaml` 已把
  **`byd_bb` 的 key 绑成 `lt+rt+dpu`**，即物理手柄 `LT+RT+十字键上` 本来就能触发。

`sim2real_master_node` 未 strip，`DefaultControllerNode::joyCallback`
（0x1537cb0）的匹配逻辑是逆向得到的事实：

1. 只有机器人 FSM 处于运行态（`obj+240 ∈ {2,3,9,10}`）才处理组合键；
2. `lt` 按下 ⇔ `lt < -0.5`，`rt` 同理；`dpu` 按下 ⇔ `dpad_vertical == +1.0`
   （`dpl/dpr/dpd` 分别是 `+1/-1/-1`）；其余按键按下 ⇔ 值**恰好 `== 1.0`**；
3. 把按下的键按固定顺序拼成键串（`lt, rt, a, b, x, y, l, r, rb, lb, back,
   start, center, dpl, dpr, dpu, dpd`，首个不加 `+`），与配置 key 做**整串相等**
   比较 —— 多按任何一个键都不匹配；
4. 命中后 `Joy::reset()`，再走 `prePolicyChangeShouldExecute()`，
   最后 `Sim2Real::changePolicy(name, policy_name, bool)`。

因此控制器侧注入一条 `sim2real_msg/Joy`：

```
lt = -1.0, rt = -1.0, dpad_vertical = +1.0, 其余全部 0.0
```

就等价于现场按键。单条消息足够（厂商命中后会 reset 自己的 Joy 缓存），
多发只会刷 `already looping, ignoring` 日志，所以默认 `pulse_count: 1`。

---

## 2. 需求第 7 节接口表（回填）

| 项 | dance-1 的实现 |
| --- | --- |
| ROS 接口 | 无 service / 无 actionlib；通过 `/joy_msg`（`sim2real_msg/Joy`）注入厂商组合键，触发厂商策略 `byd_bb` |
| 消息类型 | `sim2real_msg/Joy`（控制桥经 `/joy_msg_web` → `cmd_vel_mux` → `/joy_msg`） |
| 请求参数 | `action_id="dance-1"`；不接受 direction / state / speed（speed 只能是 `default` 或缺省） |
| 默认速度 | 由厂商策略决定，本侧不下发速度；平台 `speed:"default"` 仅占位 |
| 动作时长 | 厂商 `motion_len: 1000.2` 帧（20~33s，取决于控制频率）。桥上动作锁窗口 `actions/dance-1/duration_s`（默认 30s），上限 `max_s`（默认 45s）；**实测时长待联调标定** |
| 结束条件 | 厂商策略自然结束（`back_to_walk: true` 自动回行走策略）；桥上到 `duration_s` 后释放动作锁并结束日志 |
| 是否可中止 | **否（v1）**。厂商 `joyCallback` 只把同名动作当作 `already looping` 忽略，没有"中止当前动作"的键；桥上 `stop` 不会中止厂商策略 |
| 中止方式 | 立即停车只能靠物理急停 / 断电（`/robot_emergency_stop`：`LT+RT+Xbox` → `/power_switch_control`）。平台上发 `stop` 时控制器侧行为：立刻停桥上所有运动输出、记为 `aborted_by_stop`、写 WARN 日志，但厂商舞步会自行跳完 |
| 前置状态 | 要求 `/sim2real_state_info.state == "running"`（已使能行走）；`standing/standby/sitting/init`/未知状态一律拒绝并记录（对应验收 A-17） |
| 动作中收到 move | **忽略并限频记录**，不排队、不中止动作（平台需要先 stop 再 move） |
| 动作中收到 state | **忽略并记录**（stop 优先级最高） |
| 动作中再次触发（平台或手柄） | 动作锁非阻塞获取失败 → 丢弃 + WARN（不并发、不排队） |
| 失败 / 超时 | 注入失败、被 stop 打断、异常 → 保持零速、**不重试**、记录 `result` 字段；动作线程异常不污染 MQTT/ROS 回调 |
| 手柄话题 / 类型 | 默认 `/joy_msg_teleop`（`sim2real_msg/Joy`，`joy_teleop` 输出，与厂商判定同源）；`joy/source: raw` 时订阅 `/joy`（`sensor_msgs/Joy`） |
| LT / RT / 十字键上 字段与下标 | `joy_msg` 模式：字段 `lt` / `rt` / `dpad_vertical`；`raw` 模式：`axes[2]` / `axes[5]` / `axes[7]` |
| 按下阈值 | `lt/rt < -0.5`，`dpad_vertical == +1.0`（判定容差 0.1）；`raw` 模式 `joy/pressed_threshold: 0.5` |
| 去抖时间 | `joy/debounce_ms: 80`（边沿后去抖），另有 `joy/min_interval_ms: 1500` 最小触发间隔 |
| 手柄与平台同时在线 | 允许。两侧共用同一个 `run_action()` 和同一把动作锁，先到先得，后到丢弃并记录（A-16） |
| 遥测反映字段 | `/control_bridge/status`（latched，2s 心跳）：`action:{id,label,source,phase,duration_s,result}`、`joy:{fired,debounced,rate_limited,armed,held}`；机器人状态仍由遥测桥发布 `.../state` |

### 触发链路

```
平台按钮 → ControlService → MQTT action/dance-1 ─┐
                                                ├→ control_bridge.run_action("dance-1")
手柄 LT+RT+十字键上 → /joy → joy_teleop →        │     ① 零速 0.25s
        /joy_msg_teleop ────────────────────────┘     ② 状态检查（running）
                                                      ③ 注入 /joy_msg_web 组合键
                                                      ④ 有界等待（动作锁 30s）
```

### 为什么这是一个"唯一触发源"设计

厂商自己就能被 `lt+rt+dpu` 触发，如果手柄原帧直通 `/joy_msg`、桥又注入一份，
厂商在同一时刻可能收到两条组合键（它的去重只看"同名动作是否还在跑"，
不能保证只执行一次）。因此：

- `cmd_vel_mux` 订阅 `/control_bridge/status` 心跳（2s 一次，`bridge_timeout_s: 3.0`）；
- **桥活着**时，mux 丢弃手柄直送的 `lt+rt+dpu` 帧，只由桥注入 → 全链路只有一次触发；
- **桥挂了/心跳超时**时自动失效（fail-open），手柄回到厂商原生触发，动作仍然可用
  （此时不经过 `run_action` 的动作锁，属已知降级，见 §6）。

`suppress_action_combo: false` 可一键关掉该接管（用于对比排查）。

---

## 3. 配置项

`config/control_bridge.yaml` 新增（其余保持不变）：

```yaml
timeouts:
  action_ttl_ms: 10000     # 平台动作 TTL 兜底

actions:
  pulse_count: 1           # 注入组合键帧数（厂商命中后 reset，1 帧够）
  pulse_period_s: 0.06
  zero_hold_s: 0.25        # 动作前零速保持
  dance_1:
    duration_s: 30.0       # 兜底窗口（正常由厂商状态判定舞毕）
    max_s: 45.0
    state_detect: true     # true = 用 /sim2real_state_info 状态切换判舞毕（§10）
    vendor_policy: "byd_bb"
    min_hold_s: 0.5        # 注入后至少观察这么久再接受结束信号
  release_hold_s: 1.5      # 动作结束后立即释放 web 优先；平台近 N 秒有指令则保留

joy:
  enabled: true
  source: "joy_msg"        # joy_msg | raw
  topic: "/joy_msg_teleop" # source=raw 时一般是 "/joy"
  lt_index: 2
  rt_index: 5
  dpad_up_index: 7
  pressed_threshold: 0.5
  debounce_ms: 80
  min_interval_ms: 1500

status:
  heartbeat_s: 2.0
```

`launch/control.launch`、`launch/cmd_vel_mux.launch` 给 mux 增加：

```xml
<param name="suppress_action_combo" value="true"/>
<param name="bridge_status_topic" value="/control_bridge/status"/>
<param name="bridge_timeout_s" value="3.0"/>
```

---

## 4. 本轮验证（没有真触发机器人）

约束：允许测连通性，**不得真正触发动作**。因此本轮只做静态/离线验证：

| 验证 | 结果 |
| --- | --- |
| `python3 -m unittest discover -s test -v` | **44 passed**（原 24 + 新增 20） |
| `python3 -m py_compile` 四个脚本 | 通过 |
| `validate_command` 对 `action/dance-1` 的接受/拒绝矩阵 | 单测覆盖（未知 id、缺 id、带 direction/state、非 default speed） |
| 组合键判定与厂商语义一致性 | 单测覆盖（少按/多按/方向错/摇杆不影响） |
| 边沿 + 按住只触发一次 + 松开重触发 + 去抖 + 最小间隔 | 单测覆盖 |
| TTL 10s 截断与过期丢弃 | 单测覆盖 |
| 现场 ROS/MQTT 连通性 | 未联网下发任何 `/joy_msg*` 或 `/cmd_vel*`；`dry_run` 参数保持 false，但**未执行任何 action** |

### 4.1 干跑联调（`tools/dance_smoke.py`，dry_run 强制打开）

`python3 tools/dance_smoke.py --force-running` 把"平台指令 -> 桥 -> 动作执行器"整条链路
跑一遍（状态门控在本进程内伪造为 `running`，`dry_run=True` 保证不发布任何运动/手柄消息）：

```
ACTION dance-1 received session=smok...01 seq=1 ttl=10.00s
action dance-1 START source=platform
[dry-run] action dance-1 joy pulse {'lt': -1.0, 'rt': -1.0, 'dpad_vertical': 1.0} (1/1)
action dance-1 from platform dropped, dance-1 already running (source=platform, 0.9s)
expired action dance-1 seq=3 (...) dropped
unknown action_id rejected (unsupported action_id: 'jump-9'), total=1
action dance-1 END source=platform ok=True reason=None duration=3.03s
publish counts = {'joy': 0, 'cmd': 0, 'status': 7}
```

不带 `--force-running` 时（现场当前状态 `init`）得到的是安全侧行为：

```
action dance-1 END source=platform ok=False reason=bad_state:'init' duration=0.26s
```

即：**机器人不在 running 时动作被状态机拒绝并记录**（对应 A-17）。
`publish counts.joy/cmd` 在两种模式下都是 0，证明本进程没有任何真实下发。

---

## 5. 第 9 节验收记录（实机待做）

| 用例 | 期望 | 状态 |
| --- | --- | --- |
| A-01 平台点击跳舞1 | 只执行一次，结束回静止 | 待实机 |
| A-02 手柄 LT+RT+上 | 只触发一次 | 待实机 |
| A-03 单独按键 | 不触发 | 单测已覆盖，待实机 |
| A-04 按住不放 | 只触发一次 | 单测已覆盖，待实机 |
| A-05 松开重按 | 再次触发 | 单测已覆盖，待实机 |
| A-06 动作中 stop | 立即停车/安全中止 | 待实机（**已知限制**：厂商舞步不可中止，见 §6） |
| A-07 动作中 move | 忽略并记录 | 已实现（`_handle_move` 提前返回并限频告警），待实机 |
| A-08 动作中再次触发 | 丢弃不并发 | 干跑已验证（`already running ... dropped`），待实机 |
| A-09 未知 action_id | 丢弃告警 | 单测 + 干跑已验证（`unknown action_id rejected`） |
| A-10 过期动作 | 丢弃 | 单测 + 干跑已验证（`expired action ... dropped`） |
| A-11 重复 sequence | 丢弃 | 复用既有会话/序号过滤，待实机 |
| A-12 旧会话 | 动作丢弃 | 复用 `_accept_session`，待实机 |
| A-13 验签失败 | 丢弃 | 既有逻辑，已由 24 条单测覆盖 |
| A-14 Broker 断连 | 800ms 内停车 | 既有逻辑，待实机 |
| A-15 进程被杀/异常退出 | 停车，重启静止 | 既有逻辑（R1 风险仍在），待实机 |
| A-16 平台+手柄同时触发 | 只执行一个 | 已实现（共用锁 + mux 接管），待实机 |
| A-17 lock/crouch 下触发 | 拒绝并记录 | 干跑已验证（现场 `init` 状态被拒：`reason=bad_state:'init'`），待实机 |
| A-18 日志不含 token/签名 | 满足 | 既有脱敏，动作日志只打 session 掩码/seq/action_id/时间 |
| A-19 硬件急停优先 | 不可绕过 | 未改动急停链路 |
| A-20 动作后遥测可观察 | 可观察 | `/control_bridge/status` 已加 action/joy 字段，待实机 |

---

## 6. 残余风险与已知限制

1. **dance-1 不可中止**：平台 `stop` 期间厂商策略继续跳完（最长 ~30s 量级）。
   需要"立即停"时只能物理急停/断电。若平台要求 stop 立刻静止，需要厂商提供
   "中止当前 policy" 的接口（service/按键），本侧无法绕过。
2. **动作时长以厂商状态为准（2026-12-06 已修，见 §10）**：byd_bb =
   `motion_len 1000.2` 帧 @ `rl_ctrl_f: 50` ≈ 20s；此前固定等 30s 窗口再等
   `session_idle` 3s，舞毕后手柄被压 15s 左右。现在舞毕由
   `/sim2real_state_info`（`post policy change` / 策略切回走路）判定，
   `duration_s: 30.0` 只作兜底。
7. **舞毕放权不抢平台**：动作结束后若平台在 `release_hold_s`（1.5s）内下发过
   指令（管理员接管中），则保持 web 优先、不把会话交还手柄；手柄空闲时立刻
   交还（mux `web_hold` 0.5s + 回中 0.3s 后生效）。
3. **桥挂掉的降级**：心跳超时后 mux 恢复手柄原帧直通，此时手柄触发不经过
   `run_action`（无动作锁、无 start/end 日志），这是为了不让动作功能依赖桥存活。
4. **`/sim2real_state_info` 是事件式 latched**：状态值滞后于真实 FSM 数百 ms，
   仅用于"是否允许动作"的粗粒度门槛。
5. **组合键阈值依赖厂商实现**：若日后升级 sim2real 改了按下判定
   （阈值 / 键串顺序 / 其它按键的 `== 1.0` 判定），需重新核对本文 §1。
6. **接管期手柄单一路径**：控制桥心跳新鲜时，mux 会丢掉 `lt+rt+dpu` 的原帧，
   于是现场的组合键一定经过 `run_action`（有动作锁与日志），代价是——当
   `run_action` 因状态机拒绝（例如机器人还在 `init`）时，手柄这次按下**不会**
   像以前那样让厂商自己跳舞。要恢复厂商原生行为：
   `rosparam set /cmd_vel_mux/suppress_action_combo false`。

---

## 7. 部署与联调

```bash
# 1) 同步代码后重启控制链路（先停后起，mux 必须先占住 /cmd_vel、/joy_msg）
rosnode kill /control_bridge /cmd_vel_mux
roslaunch robot_bringup control.launch          # output_enabled=true, dry_run=false

# 2) 观察状态与心跳（应每 2s 有一条，action=null）
rostopic echo /control_bridge/status

# 3) 平台侧联调：点"跳舞1"，机器人侧应看到
#    control bridge: ACTION dance-1 received session=... seq=... ttl=9.9s
#    control bridge: action dance-1 START source=platform
#    control bridge: action dance-1 END source=platform ok=True reason=None duration=30.0s

# 4) 手柄联调：LT+RT+十字键上，应看到
#    control bridge: joy combo lt+rt+dpad_up detected -> action dance-1

# 5) 排错开关：mux 关闭接管（观察厂商原生触发是否正常）
rosparam set /cmd_vel_mux/suppress_action_combo false
```

干跑模式（不向任何运动话题发布，只打日志）：

```bash
roslaunch robot_control_bridge control_bridge.launch dry_run:=true
# 日志里会出现：control bridge: [dry-run] action dance-1 joy pulse {...}
```

日志位置：`~/.ros/log/<run_id>/rosout.log`（节点名 `control_bridge` / `cmd_vel_mux`）；
关键字 `ACTION` / `action dance-1` / `joy combo` / `suppress`。

### 7.1 2026-12-01 16:19 现场部署记录

`setsid nohup roslaunch robot_bringup control.launch` 起在后台（日志 `/tmp/control_launch2.log`），
两个节点均从 `devel/lib/robot_control_bridge/*.py` 的 catkin relay 启动：

| 检查项 | 结果 |
| --- | --- |
| `/cmd_vel_mux`、`/control_bridge` 存活 | ✅ `rosnode ping` 有应答 |
| `/control_bridge/status` 含新字段 `action`/`joy` | ✅ `mqtt:true, state:"init", seq:-1, session:"<none>"` |
| 状态心跳（给 mux 判活） | ✅ 每 ~1.9s 一条（`ros_hz` 0.53Hz） |
| 参数加载 | ✅ `actions.dance_1{duration_s:30,max_s:45,zero_hold_s:0.25}`、`joy{source:joy_msg,topic:/joy_msg_teleop,debounce_ms:80}`、`suppress_action_combo:true`、`output_enabled:true`、`dry_run:false` |
| MQTT | ✅ 订阅 `wondermeet/robot/HT-004/control`（QoS1） |
| 手柄链路恢复 | ✅ `cmd_vel_mux: teleop joy_msg re-armed`，`/joy_msg` 发布者是 `/cmd_vel_mux` |

**联调探针（不触发动作）**：在 `/joy_msg_teleop` 上注入**一帧** `lt=-1.0, rt=-1.0, dpad_vertical=+1.0`：

```
cmd_vel_mux: suppressed teleop lt+rt+dpu (owned by control_bridge)
control bridge: joy combo lt+rt+dpad_up detected -> action dance-1
control bridge: action dance-1 START source=joystick
control bridge: action dance-1 rejected, robot state='init' (need running)
control bridge: action dance-1 END source=joystick ok=False reason=bad_state:'init' duration=0.31s
```

`rostopic echo /joy_msg` 期间没有出现带 `lt=-1.0` 的组合帧 → **厂商侧没有收到触发**，机器人没动。
即"手柄 -> 桥检测 -> mux 屏蔽原帧"这条链路在现场是通的；等 `unlock` 到 `running` 后同一路径就会真的起跳。

### 7.2 部署陷阱：catkin relay 不能当模块 import

`devel/lib/robot_control_bridge/control_protocol.py` 是 catkin 生成的 relay 包装：

```python
python_script = '.../src/robot_control_bridge/scripts/control_protocol.py'
with open(python_script) as fh:
    context = {'__name__': __name__, '__file__': python_script, ...}
    exec(compile(fh.read(), python_script, 'exec'), context)
```

`exec` 用的是**独立 dict**，所以把 relay 当模块 import 得到的是一个几乎空壳的模块
（函数都在那个临时 dict 里），第一次访问任何符号就 `AttributeError`。
roslaunch 起节点时 `sys.path[0]` 正是该 relay 目录，于是 `import control_protocol` 命中 relay
——2026-12-01 第一次部署时 `cmd_vel_mux` 的每个 joy 回调都抛
`AttributeError: module 'control_protocol' has no attribute 'is_dance_combo'`，手柄被堵死。

修复：两个脚本在 import 本地模块之前，先把自己的源码目录插到 `sys.path[0]`：

```python
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
```

（`control_bridge.py` 原先就有；本次给 `cmd_vel_mux.py` 补上。relay 里的 `__file__`
被指回源码路径，所以这行拿到的是 `.../scripts` 目录。）
---

## 8. 行为状态不可观测的兜底（2026-12-01 补，处置"web 点不动"）

### 8.1 现象

平台侧 `channel_connected=true`、`online=true`，点「解锁」「前进」在网页上没有任何反应；
桥日志里是：

```
control bridge: move seq=7 ignored, robot state=None (need running)
control bridge: state=stand requested (current=None)
control bridge: stand rejected in transient state None
```

但机器人其实一直在跑默认策略（`/fsm_state = 5`、`EXEC_DEFAULT`）。

### 8.2 根因

`/sim2real_state_info`（`sim2real_msg/StateInfo`）**只在状态切换的那一瞬间发一条，没有 latch**：

```
$ rostopic info /sim2real_state_info
Publishers: /sim2real_master_node
Subscribers: /control_bridge, /fsm_mqtt_bridge
```

控制桥是在状态切换**之后**才启动的，因此永远收不到那一帧，`self.robot_state` 一直是 `None`。
而 `move` / `action` 都要求 `state == "running"`，`unlock` 要求 `current is not None`
——全部被门控拒绝。遥测桥的 `operating_state` 也同时退化成 `执行默认策略(EXEC_DEFAULT)`。

### 8.3 处理

用持续发布的行为模式机 `/fsm_state`（`std_msgs/Int32`，10 Hz）兜底，只认"正在执行策略"的三个模式：

| fsm 值 | 名称 | 兜底成 |
|---|---|---|
| 5 | `EXEC_DEFAULT` | `running` |
| 6 | `EXEC_CUSTOM` | `running` |
| 7 | `EXEC_REMOTE` | `running` |
| 8 | `PROTECTION_SHUTDOWN` | **不兜底**（None） |
| 0–4、9–16 | INIT / ERROR / 候选 / 标定 / 示教 / 开发 | **不兜底**（None） |

配置项（`config/control_bridge.yaml`）：

```yaml
state:
  fsm_fallback: true     # 关掉就退回"只信 /sim2real_state_info"
  fsm_timeout_s: 3.0     # /fsm_state 静默超过这么久就不再兜底
topics:
  fsm_state: "/fsm_state"
```

`/control_bridge/status` 里可以直接看出当前用的是哪个来源：

```json
{"state": "running", "state_source": "fsm", "fsm": 5, ...}
```

`state_source` 为 `state_info` 表示事件话题可用、为 `fsm` 表示走兜底、为 `null` 表示两者都没数据。
兜底生效时会限频（60 s 一条）打：

```
control bridge: /sim2real_state_info 静默，用 /fsm_state=EXEC_DEFAULT(5) 兜底 state='running'
```

### 8.4 为什么不直接把 `/fsm_state` 当唯一来源

`EXEC_*` 只说明"模式机在执行"，不说明步态/策略具体是哪一套；`/sim2real_state_info` 带着
`policy_name` / `policy_file_name`，是更权威的语义。所以策略是**事件话题优先、模式机兜底**，
而不是替换。

### 8.5 单测

`test/test_state_fallback.py`（7 条）锁定：

- 5/6/7 → `running`
- 8 与所有非 `EXEC_*` → `None`（宁可拒绝，也不要把保护停机误判成可执行）
- `age_s` 超过 `fsm_timeout_s`、`age_s=None`、`code=None`、`enabled=False` → `None`
- 非数字输入不抛异常
## 9. 「站立」没反应：按键语义与状态兜底的坑（2026-12-04 修复）

### 9.1 现象

平台点「站立」，HTTP 返回 `accepted: true`，机器人纹丝不动。桥日志：

```text
control bridge: state=stand requested (current='running')
control bridge: pulse lock attempt 1/2 ended in 'running' (expected ['standby', 'standing'])
control bridge: pulse lock attempt 2/2 ended in 'running' (expected ['standby', 'standing'])
```

### 9.2 两个叠加的错

1. **按键语义错**：`stand` 分支在 `current == "running"` 时发的是 `lock`（`lt+rt+lb`）。
   现场实测（同一台 HT-004）：
   - 机器人蹲着时发 `lt+rt+start`（= `stand` 脉冲）**立刻起身**：膝盖 `l_calf 1.55 → 0.02`，
     `/sim2real_state_info` 报 `state:"standing"`；
   - 蹲着时发 `lt+rt+lb` **毫无反应**；站直后发 `lt+rt+lb` 才会在 `standby`/`running`
     之间切换（连发多条会来回切，因为它是"每隔一条翻转一次"的沿检测键）。
   → `lb` 是**站立姿态下**的使能开关，不是"起身"；起身只认 `start`。
2. **兜底状态不可用于姿态判断**：`current` 很可能来自 `/fsm_state` 兜底（`EXEC_DEFAULT(5)`
   → `running`）。蹲着的机器人同样是 `EXEC_DEFAULT`，于是被判成 `running`，进了错分支。
   详见 §8。

### 9.3 修复

- `control_bridge.py` 新增 `_state_trusted()`：只有 `/sim2real_state_info` 真的报过状态
  才返回 True（`robot_state is not None`），兜底值一律不算。
- `_execute_state("stand")` 改为：**可信**且 `state ∈ {standing, standby, running}` → 直接
  返回「already standing」；其余情况（含不可信、`init`、`sitting/lie down/lying`）一律发
  `start` 并校验。
- 不再有 "running → 发 lb" 的分支。

### 9.4 验证（平台 API 全链路，2026-12-04 10:51）

```text
POST /control/takeover                  -> 200 session=EPts...dA
POST /control/commands {state: crouch}  -> 200 accepted seq=1
  日志: state=crouch requested (current='running') / crouch complete
  关节: l_calf 1.57, r_calf 1.53   （确实蹲下）
POST /control/commands {state: stand}   -> 200 accepted seq=2
  日志: state=stand requested (current='init') / stand complete
  关节: l_calf 0.02, r_calf 0.02   （确实站起）
```

### 9.5 回归测试

`test/test_protocol.py` / `test/test_action.py` / `test/test_state_fallback.py` 共 51 条通过；
`py_compile` 通过。

---

## 10. 舞毕判定：用厂商状态切换替代固定 30s 窗口（2026-12-06 修复）

### 10.1 现象

手柄触发跳舞后，**20~30s 手柄完全失控**（不是手柄闲置/死区函数），舞跳完了
还要等几秒才能接管。

### 10.2 根因（时间叠加）

| 来源 | 时长 | 说明 |
| --- | --- | --- |
| 桥 action 锁窗口 | `duration_s: 30.0` | `_run_action` 固定等满，不看厂商是否跳完 |
| 桥 web 会话 | `session_idle_s: 3.0` | 动作结束后还要 3s 无操作才 `active=False` |
| mux web 优先 | `web_hold_s: 0.5` | web 静默 0.5s 后才退回手柄 |
| mux 回中重装 | `rearm_neutral_s: 0.3` | 手柄须回中 0.3s 才恢复 |

合计约 33s，而 byd_bb 本体只有约 20s（`motion_len 1000.2` 帧 @ `rl_ctrl_f: 50`）。

### 10.3 关键证据：厂商状态切换序列

`/home/hightorque/.ros/log/*/fsm_mqtt_bridge-1.log`（2026-12-01 11:32，
`byd_small_kick` 完整生命周期）显示 `/sim2real_state_info` 每次策略切换都发布：

```text
running (policy=amp)                     稳态走路
running (policy=lr)                      动作准备
pre policy change (policy=lr)
running (policy=byd_small_kick)          动作开始
post policy change (policy=byd_small_kick)   动作结束（厂商自己的标记）
post policy change (policy=amp)
running (policy=amp)                     回到走路
```

所以**不需要猜时长**：`state == "post policy change"` 就是舞毕信号。

### 10.4 改动

- `control_bridge.py`
  - `_on_state_info` 记录 `(seq, monotonic, state, policy, policy_file)` 到
    `state_history`（deque 64），供动作期间回溯。
  - 新增 `_state_baseline()` / `_dance_end_signal()`：只看注入之后的新消息，
    命中 `post policy change` 或"动作策略切回其它策略"即返回结束信号。
  - `_run_action` 等待循环从"固定 deadline"改为"事件优先 + deadline 兜底"，
    `time.sleep(0.05)`，并把 `end_signal` 写进日志与 `/control_bridge/status`。
  - `finally` 里若平台最近 `release_hold_s`(1.5s) 内没有指令，**立即**
    `active=False`（不等 `session_idle`），mux 0.5s 后把控制权交回手柄；
    平台已接管则保持 web 优先，不抢控制。
  - `"init"` 占位态不再当作权威状态：`_state_source`/`_state_trusted`/
    `_current_state` 都回落 `/fsm_state`（顺带修掉 master 重启后
    `action ... rejected, robot state='init'` 的问题）。
- `config/control_bridge.yaml`：新增 `dance_1.state_detect`、`vendor_policy`、
  `min_hold_s`、`actions.release_hold_s`。
- `/control_bridge/status` 新增 `policy` 字段，`action.end` 暴露本次结束信号。

### 10.5 预期效果与验证

- 舞毕后到"手柄能动"：原来的 ~15s 尾巴 → **0.5~1s**（mux `web_hold` + 回中）。
- 验证看日志：
  ```text
  control bridge: action dance-1 END source=joystick ok=True reason=None end=post_policy_change duration=20.xxxs
  control bridge: action dance-1 over -> web session released, teleop takes over once mux web_hold expires
  ```
  `end=window_timeout` 说明没收到厂商状态切换（厂商升级了状态名/没发），
  此时行为退回老的 30s 窗口（安全，只是慢）。
- 单测：`test/test_action.py` 覆盖 `_dance_end_signal` 的 6 种序列
  （开场、post policy change、策略切回、残留旧消息、无状态、无 policy 兜底）。
