# 设计决策（Mini Pi 版）

记录“为什么要这么写”，避免后来者把安全约束当成历史包袱删掉。
原 `main`（Plus）版有 9 条决策 D1–D9，群控与 dance-1 相关条目在本分支已删除或收窄。

## D1 必须有 cmd_vel_mux（单写者）

平台和手柄都会想控制车。`/cmd_vel` 若有两个发布者，后到的消息会把前一个覆盖，出现“手柄回正时车
继续跑”的经典事故。所以：

- `cmd_vel_mux` 是 `/cmd_vel`、`/joy_msg` 的唯一发布者；
- 平台侧走 `/cmd_vel_web`、`/joy_msg_web`，手柄侧走 `/cmd_vel_teleop`、`/joy_msg_teleop`；
- mux 用 `rosgraph.Master.getSystemState()` 自查第三方发布者，一旦发现就暂停转发并打 `conflict`。

代价：必须把厂商 `joy.yaml` 的输出话题改成 `*_teleop`（不能对 include 做 remap，否则
`sim2real_master_node` 的订阅一起被改掉）。

## D2 四个姿态动作的脉冲形状照抄手柄（不可“优化”）

`joy_teleop` 的模式切换按键语义是按“沿”翻转的：

| 动作 | 脉冲 | 条数 | 原因 |
| --- | --- | --- | --- |
| `stand` 站立 | `lt=-1, rt=-1, start=1` | 1 | `start` 每条都 sleep 1.5 s，发两条会重复触发 |
| `unlock` 解锁 | `lt=-1, rt=-1, lb=1` | 2 | `lb` 用静态标志做沿检测，发两条恰好翻转一次 |
| `lock` 锁定 | `lt=-1, rt=-1, lb=1` | 2 | 同上 |
| `crouch` 蹲下 | `lt=-1, rt=-1, rb=1` | 1 | `rb` 同 `start` |

`lt=rt=-1` 是“无扳机”约定，不能省：厂商逻辑会先判断扳机是否归零。

## D3 姿态动作串行 + 零速保持

同一时刻只允许一个姿态动作在途（队列长度 1，后到的覆盖前一个）：

1. 先发 0.25 s 零速（`_hold_zero`），避免带着行走速度做站/蹲；
2. 再发按键脉冲（周期间隔 60 ms）；
3. 最后静默 0.6 s，期间持续发零速、且**可被 STOP 打断**（`stop_serial` 递增 + `abort_state`）。

## D4 没有回读校验（Mini Pi 的硬限制）

Plus 有 `/sim2real_state_info`，可以“发脉冲 → 等状态落到 running → 失败重试”。
Mini Pi 的底座根本不发布这个话题（源码里只有 `fsm_state_topic`，`strings` 也搜不到 state_info），
所以本分支：**发完不校验，日志写 `done (no feedback on Mini Pi, verify visually)`**。

这是刻意的取舍，不是漏写。想加回校验，先确认机型有 state_info。

## D5 会话与 TTL

- 会话 `session_id` 变化即开新会话，空闲 3 s 自动结束；
- `move` TTL 800 ms：平台按住才走，超时立即零速；
- `state` TTL 30 s：姿态动作是“一次性指令”，不用持续心跳；
- `stop` 优先级最高：抢队列、清空姿态动作、立刻零速，并记住 `last_stop_issued_at`，
  比它更早签发的 `move` 一律拒绝（防止乱序重放让车突然动）。

## D6 速度默认值

| 方向 | 速度 |
| --- | --- |
| forward / backward | 0.30 m/s |
| strafe（左移/右移） | 0.35 m/s |
| turn（左转/右转） | 1.00 rad/s |

比 Plus 保守（Plus 是 .35/.45/1.20）：Mini Pi 轴距短、自重大，先稳再快。改 `control_bridge.yaml` 的
`speeds:` 即可，不需要改代码。

## D7 fail-closed

任何不确定都选“不动”：

- 验签失败、型号不符、TTL 过期 → 丢弃；
- `/fsm_state` 超过 3 s 没更新 → 不认为是 running，`move` 被拒；
- `/cmd_vel` 被别人占用 → 暂停转发；
- 节点退出 → `shutdown` 补发 3 条零速 Twist。

## D8 遥测只读、不碰运动

`robot_mqtt_bridge` 只订阅 `/fsm_state`、四个电池话题、`/diagnostics`，只往 MQTT 发；
不发布任何 ROS 话题，不写 `/cmd_vel`。所以它崩了随便重启，没有安全风险（`Restart=always`）。

## D9 为什么删掉群控与 dance-1

- 群控（`group-` 会话只放行 `turn_left/turn_right`）是 Plus 平台联调阶段的临时能力，Mini Pi 不用；
- dance-1 依赖 `~/action_library` 与 `~/audio`，Mini Pi 镜像里没有，硬留着只会给平台一个必然失败的动作。

删掉后协议面收缩为 `move / state / stop` 三种 action，平台侧也更简单。
