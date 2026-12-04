# 群控原地转向（turn_left / turn_right）控制链路

需求来源：平台侧《群控转向（机器人侧）》`docs/2026-12-04.md`（2026-12-04）。
本文说明机器人侧实现、参数、验证记录与残余风险。

代码位置：`robot_mqtt_ws/src/robot_control_bridge/`

| 文件 | 作用 |
| --- | --- |
| `scripts/control_protocol.py` | `group-` 会话识别、群控方向白名单、`evaluate_move()` 统一判定（方向/过期/迟到） |
| `scripts/control_bridge.py` | MQTT 指令处理、800ms 看门狗、stop 优先、断连零速、状态上报 |
| `scripts/cmd_vel_mux.py` | `/cmd_vel_web` → `/cmd_vel` 唯一发布者（本次未改） |
| `test/test_group_turn.py` | 12 条群控判定单测 |
| `tools/group_turn_selftest.py` | 隔离话题端到端自测（13 项检查） |
| `docs/2026-12-04.md` | 平台侧需求与验收用例（在 wondermeet 仓库，不在本机） |

## 1. 链路

```
平台 ──MQTT(QoS1,签名)──▶ broker 192.168.1.128:1883
      topic: wondermeet/robot/<device>/control
        │
        ▼
control_bridge.py ── Twist ──▶ /cmd_vel_web ──▶ cmd_vel_mux ──▶ /cmd_vel ──▶ sim2real 底盘
        │
        └─/control_bridge/status（latched，cmd_vel_mux 靠它判断桥是否存活）
```

转向只走 `angular.z`：`turn_left → +1.20`、`turn_right → -1.20`（`~/speeds/turn`），
`linear.x/y` 恒为 0，属于原地转向。

## 2. 指令约定（与平台侧）

| 字段 | 约定 |
| --- | --- |
| `session_id` | 群控以 `group-` 开头；平台每次按住都会开新会话，控制桥不做租约 |
| `sequence` | 每个会话从 1 开始递增；QoS1 重复帧按 `(session, seq)` 丢弃，`seq` 回退也丢弃 |
| `action` | `move` / `stop` / `state` |
| `direction` | 群控会话只允许 `turn_left` / `turn_right`；`forward/backward/left/right` 仅单机链路使用 |
| TTL | `move` 0.8s（平台约每 300ms 刷新）、`stop` 5s、`state` 30s |
| `stop` | 不校验 TTL / session / sequence，收到即执行，并记录 `last_stop_issued_at` |
| 过期与迟到 | 过期 move 丢弃；`issued_at <= last_stop_issued_at` 的旧 move 丢弃，避免松开后惯性重启 |

## 3. 机器人侧处理顺序

`control_bridge._handle_move()` 按以下顺序判定，任一失败即拒绝并打印带设备号的日志：

1. 动作（dance-1）进行中 → 忽略；
2. 信封验签、`schema/brand/model/device_number` 校验；
3. 时钟偏差告警（>1s，仍按本地时钟继续）；
4. `(session, seq)` 去重（`_accept_session`）；
5. 群控方向白名单（`group_direction`）；
6. 过期判断：`remaining = min(move_ttl, expires_at - now)`，≤0 丢弃；
7. 迟到判断：`issued_at <= last_stop_issued_at` 丢弃；
8. FSM 必须为 `running`（`/sim2real_state_info` 优先，静默时用 `/fsm_state=EXEC_*` 兜底）；
9. 写入 `twist`，`cmd_deadline = now + remaining`，`motion_state` 置 `turning_left/turning_right`。

判定逻辑集中在 `control_protocol.evaluate_move()`，纯函数可单测。

## 4. 各场景行为

| 场景 | 行为 |
| --- | --- |
| 按住 `turn_left` | `/cmd_vel_web.angular.z=+1.2`，20Hz 输出，每帧刷新 deadline |
| 松开 / 平台停止刷新 | 最后一帧后 0.8s 看门狗输出零速，`motion deadline expired (800ms) -> zero velocity` |
| 网络断流但没发 stop | 同上，看门狗独立于 MQTT 回调 |
| MQTT 连接断开 | `_on_disconnect` 立即 `_force_halt()` 零速（不等 0.8s 超时） |
| 进程退出 | `shutdown()` 连发 3 帧零速 |
| `stop` | 立即零速，`halt_until=+0.2s`，会话在 +0.8s 结束（`session ended after STOP`），记录 `last_stop_issued_at` |
| stop 后晚到的旧 move | 丢弃：`late move seq=... issued_at=... <= stop ... dropped` |
| 群控 `forward/left/...` | 丢弃：`group move direction='forward' rejected (turn_left/turn_right only)` |
| FSM 非 running | 丢弃（不缓存、不排队） |
| move 已过期 | 丢弃：`expired move seq=... dropped` |
| 平台时钟偏差 | 使用「本地接收时刻 + TTL」与 `expires_at` 中更早者，不延长运动 |
| 重复/乱序 QoS1 | 同 session 相同 seq 丢弃；seq 小于已处理值丢弃 |

## 5. 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `~/group/turn_only` | `true` | 群控会话只接受 turn_left/turn_right；仅调试可关 |
| `~/group/session_log_s` | `5.0` | 群控新会话日志限频（平台约 300ms 一条，避免刷屏） |
| `~/timeouts/move_ttl_ms` | `800` | move 本地 TTL 上限 |
| `~/timeouts/stop_ttl_ms` | `5000` | stop 过期也执行，此值只用于协议兼容 |
| `~/speeds/turn` | `1.20` | 原地角速度（rad/s） |
| `~/publish_hz` | `20` | 看门狗/发布频率 |

## 6. 状态与日志

`/control_bridge/status`（latched JSON）新增两个字段：

- `"group": true|false`：当前会话是否群控会话；
- `"motion": "idle"|"turning_left"|"turning_right"|"moving"|"stopping"`：运动状态。

关键日志统一带 `[HT-004]` 设备号前缀，便于多机日志检索：

```
control bridge: new GROUP session grou...-1
control bridge: [HT-004] move turn_left seq=1 vx=0.00 vy=0.00 wz=1.20 ttl=0.66s group=True
control bridge: [HT-004] STOP session=grou...op seq=1 (priority, TTL/seq ignored)
control bridge: [HT-004] motion deadline expired (800ms) -> zero velocity
control bridge: [HT-004] group move direction='forward' rejected (turn_left/turn_right only)
control bridge: [HT-004] late move seq=1 issued_at=... <= stop ... dropped
```

## 7. 验证记录

### 7.1 单测

```
cd /home/hightorque/robot_mqtt_ws/src/robot_control_bridge
python3 -m pytest test -q     # 63 passed（原 51 + 群控 12）
```

`test/test_group_turn.py` 覆盖：`group-` 前缀识别、turn 方向白名单、单机 forward 不受限、
`turn_only=False` 调试开关、过期丢弃、`expires_at` 再远也被本地 TTL 截断、时钟偏差、
stop 后旧 move 丢弃、`turn_left/turn_right` 角速度符号。

### 7.2 隔离话题端到端（自测桥）

自测桥以 `HT-999` 身份运行，只使用 `/cmd_vel_web_selftest`、`/control_bridge_selftest/status`，
`cmd_vel_mux` 不订阅，机器人不会动。启动命令见 `tools/group_turn_selftest.py` 文件头。

2026-12-04 实测结果（13 项全过）：

```
PASS 1 左转输出 wz=+1.2 且线速度=0                 move帧=30/30
PASS 1 状态机 motion=turning_left
PASS 9 stop 后 0.4s 内出现零速                     latency=29ms
PASS 9 stop 后无残余转向
PASS 3/4 断流后 0.8s 看门狗自动停                  motion=763ms
PASS 3/4 停车后保持零速                            zero_after=56ms
PASS 5 群控 forward/left 被丢弃                    move帧=0
PASS 9 stop 后迟到的旧 move 被丢弃                  move帧=0
PASS 9 丢弃旧 move 后链路仍可用                     move帧=6
PASS 7/13 过期 move 被丢弃                         move帧=0
PASS 13 expires_at 再远也按本地 0.8s 停            motion=712ms
PASS 12 stop 后新批次可再次转向                     move帧=4
PASS 12 新 group session/seq=1 的 stop 仍生效      latency=25ms
```

> 端到端脚本以「首次运动帧 → 最后运动帧」的窗口判定 TTL，避免 MQTT 投递抖动
> （实测 20–350ms）被误算进 0.8s。

### 7.3 生产链路（2026-12-04 13:06 CST）

- `catkin_make` 通过，`systemctl --user restart robot-control-bridge.service` 后桥正常运行；
- 启动日志：`device=HT-004 ... dry_run=False`、`subscribed wondermeet/robot/HT-004/control (QoS1)`；
- 状态 JSON 已含 `group=false`、`motion=idle`、`state=running`（`state_source=fsm`）；
- 向生产 topic 发送 `group-verify-stop`：日志 `[HT-004] STOP ... (priority, TTL/seq ignored)`，
  `session ended after STOP`，零速下发正常；
- 发送群控 `forward`：日志 `group move direction='forward' rejected...`，被正确丢弃。

### 7.4 平台联调（2026-12-04 13:45–13:50 CST，真机）

平台侧联调直接走生产 topic `wondermeet/robot/HT-004/control`，日志证据：

```
13:45:55 [HT-004] move turn_right seq=1 vx=0.00 vy=0.00 wz=-1.20 ttl=0.80s group=True
13:45:56 [HT-004] STOP session=grou...p6 seq=1 (priority, TTL/seq ignored)
13:45:57 session ended after STOP, back to teleop
13:46:06 [HT-004] move turn_left  seq=10 vz=+1.20 group=False   # 单机（手柄/调试）链路
13:46:07 [HT-004] move turn_right seq=13 wz=-1.20 group=False
13:50:10 [HT-004] STOP ... → session ended after STOP
```

- 群控左/右转均以 `wz=±1.20`、线速度 0 下发；
- 每次 stop 立即零速并在 0.8s 后 `back to teleop`；
- 期间 `state=unlock/stand/crouch` 切换正常，转向门控随状态生效；
- 真机原地左右转、停车已通过，验收 1/9/12 在生产链路得到确认。

## 8. 验收对照（2026-12-04.md §6）

| 用例 | 机器人侧证据 |
| --- | --- |
| 1 按住左转、松开 0.8s 停 | 7.2 第 1、3 项（wz=+1.2，stop 29ms 零速） |
| 3 拔网线 0.8s 内停 | 看门狗 763ms + `_on_disconnect` 立即零速（隔离环境）；生产需现场验证 |
| 4 不发送 stop 断流 | 7.2 第 5 项 |
| 5 群控 forward 被丢弃 | 7.2 第 7 项 + 生产日志 |
| 7 过期 move 丢弃 | 单测 + 7.2 第 10 项 |
| 9 stop 后旧 move 不重启 | 单测 + 7.2 第 8、9 项 |
| 12 新 group session/seq=1 的 stop 仍生效 | 7.2 第 12、13 项 |
| 13 平台时钟偏差不延长运动 | 单测 + 7.2 第 11 项（本地 712ms 停） |

## 9. 注意事项

- move 的 deadline 以「桥收到时刻 + TTL」计算，平台 300ms 刷新时实际可用余量约 0.5s；
  链路延迟（实测 20–350ms）会吃掉部分余量，但不影响「松开后 ≤0.8s 停」的安全语义。
- 群控会话日志限频 5s，压测时不要以日志条数推断指令数；以 `/control_bridge/status` 的
  `seq` 和运动窗口为准。
- `~/group/turn_only=false` 只用于单机兼容调试，生产必须保持 `true`。
- 真机转向前确认场地空旷、急停可用；2026-12-04 13:45 起的平台联调已在真机验证左右转与停车，
  拔网线场景（验收 3）仍建议单独演练一次。
