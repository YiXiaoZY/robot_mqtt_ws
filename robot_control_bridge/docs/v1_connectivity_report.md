# 控制桥 v1 连通性验证报告

日期：2026-11-30 15:35–15:55（CST）
机器人：`hightorque@192.168.1.134`，device `HT-004`，ROS Noetic
约束：本次**只做接口连通性验证**，全程未向生产 control 话题发布、未向 `/cmd_vel` `/joy_msg` 写过任何真实速度或按键脉冲。

## 1. 结论

| 项 | 结果 |
|---|---|
| 协议单元测试 | 24/24 通过 |
| MQTT 连通（broker 192.168.1.128:1883） | 通，QoS1 订阅成功，12s 内 0 条消息（平台未发） |
| ROS 话题/节点 | 通，`/cmd_vel` `/joy_msg` 的 publisher 仍只有 `/joy_teleop` |
| 控制桥 dry-run（隔离话题） | 通过：验签、会话、序号、TTL、stop、状态门控均按预期 |
| 仲裁器 dry-run | 通过：`/cmd_vel_web` → `/cmd_vel_mux_dryrun` 转发正确，未碰 `/cmd_vel` |
| 真机运动 | **未执行任何运动**，符合约束 |

## 2. 环境实测

```
/cmd_vel            pub /joy_teleop            sub /sim2real_master_node
/joy_msg            pub /joy_teleop            sub /sim2real_master_node
/joy                pub /humanoid_driver       sub /robot_emergency_stop, /joy_teleop
/sim2real_state_info pub /sim2real_master_node
```

- `sim2real_msg.Joy` 可正常 `import`（19 字段），控制桥可直接构造。
- token：env 未设置；`~/.config/wondermeet/bridge_token` 存在（65 字节），权限满足。
- MQTT：TCP 可达，`connect` 成功，订阅 `.../control` QoS1 成功，未发布任何消息。

## 3. 干跑验证（话题 `wondermeet/robot/selftest/HT-004/control`）

用 `tools/fake_platform.py` 模拟平台，桥以 `_dry_run:=true` 启动（发布到 `/cmd_vel_web` `/joy_msg_web`，不落 `/cmd_vel`）。

| 用例 | 预期 | 实际 |
|---|---|---|
| 新 session 首条 move | 建会话 | 通过（`new session self...cd`） |
| standby 下 move | 拒绝 | `move ignored, robot state='standby' (need running)` |
| state stand | 执行或安全拒绝 | 已处于 standby → `stand rejected in transient state standby` |
| stop | 立即执行、结束会话 | `STOP session=... seq=3` → `session ended after STOP` |
| 坏签名 | 丢弃并告警 | `bad signature`，计数 +1 |
| 旧序号 move（seq 9 < last 10） | 丢弃 | `stale move seq=9 (last=10) dropped` |
| 过期 move（issued -10s / expires -5s） | 丢弃 | 进入 TTL 分支被丢弃 |

桥启动后的 `rosnode info` 只有：
```
Publishers: /cmd_vel_web, /joy_msg_web, /control_bridge/status
Subscribers: /sim2real_state_info
```
确认 **没有** 订阅/发布 `/cmd_vel`、`/joy_msg`。

仲裁器（`output_enabled=false`）：向 `/cmd_vel_web` 发一条零速 Twist，`/cmd_vel_mux_dryrun` 原样收到；`/cmd_vel` 与 `/joy_msg` 的 publisher 始终只有 `/joy_teleop`。

## 4. 发现的问题

1. **机器人在 15:48 重启过**（SSH 曾超时，`uptime` 归零）。重启后只有人手工起了 `roslaunch sim2real_master pi_plus_rknn.launch`；遥测桥 `fsm_mqtt.launch` **没有启动**，平台侧会显示离线。
2. **`/sim2real_state_info` 自重启后一帧都没有**：`rospy.wait_for_message(..., timeout=8)` 超时，`rostopic echo` 无输出。控制桥因此 `state=None`，`move` 被安全拒绝（`move ignored, robot state=None`）。该话题是事件式发布（只在状态变化时发一条），重启后机器人尚未进入任何可上报状态。
3. 重启前曾看到 `state='low battery'`；重启后电池 98%、功率约 39W，`/fsm_state=5 (EXEC_DEFAULT)`。
4. 时钟：桥内曾报 0.8s 偏差，定位为假平台脚本「构造报文→延时→发布」造成，非机器人时钟问题；阈值已放宽到 1.0s。仍建议实机开启 NTP。
5. `rosrun robot_control_bridge` 报 package not found —— 包未加入 devel 空间，脚本用绝对路径 `python3 scripts/xxx.py` 运行即可（launch 文件已用 `$(find ...)`，catkin 编译后正常）。

## 5. 官方 `/joy` 语义与本实现的对应

官方给的是 `/joy`（`sensor_msgs/Joy`）层面的 axes/buttons 定义；本机 `joy_teleop` 把它翻译成 `/cmd_vel` + `/joy_msg`，`sim2real_master` 只消费后两者。

| 官方输入 | 语义 | 本实现发出 |
|---|---|---|
| axes[1] 前推 | 前进 | `/cmd_vel.linear.x = +speed_forward` |
| axes[1] 后拉 | 后退 | `linear.x = -speed_backward` |
| axes[0] 左推 | 左横移 | `linear.y = +speed_strafe` |
| axes[3] 左推 | 左转 | `angular.z = +speed_turn` |
| 松开全部 | 停 | 20Hz 看门狗持续发零速；停止后 0.2s 内补零 |
| axes[2]+axes[5]（LT+RT）+ button7 START | 站立 | `/joy_msg{lt:-1, rt:-1, start:1}` ×1 |
| LT+RT + button5 RB | 蹲下 | `/joy_msg{lt:-1, rt:-1, rb:1}` ×1 |
| LT+RT + button4 LB | 解锁/锁定（切换） | `/joy_msg{lt:-1, rt:-1, lb:1}` ×2 |

不直接发布 `/joy` 的原因：该话题在本机是 `humanoid_driver` 的输出（已做 IMU 补偿），同时被 `/robot_emergency_stop` 订阅用于断电急停；向它注入会污染急停链路。

## 6. 下一步（需确认）

1. 是否重启遥测桥 `roslaunch robot_mqtt_bridge fsm_mqtt.launch`（只读上报，不影响运动）。
2. 请现场确认机器人当前姿态/状态；需要进入 standby 后 `/sim2real_state_info` 才会出现，控制桥才能放行 move。
3. 联调前唯一会改变真机行为的动作：把 `joy.yaml` 的 `walk.topic_name` 改为 `/cmd_vel_teleop`、`mode_change.topic_name` 改为 `/joy_msg_teleop`，再把仲裁器 `output_enabled` 置 true。此步确认后再做。---

## 7. 写入者切换（2026-11-30 16:38–16:45，已执行）

按"手柄与 Web 分离"方案完成切换，全程无机器人运动：

1. 备份 `sim2real/src/sim2real_master/joy.yaml` → `joy.yaml.bak.20261130-163852`。
2. 两行 `topic_name` 改为 `/cmd_vel_teleop`、`/joy_msg_teleop`；`rosparam load` 生效。
3. 重启 `/joy_teleop`（该 launch 无 respawn，需手工重启；下次整机 `roslaunch pi_plus_rknn.launch` 会自动读新 yaml）。
4. 启动 `cmd_vel_mux.py _output_enabled:=true`，随后启动 `control_bridge.py _dry_run:=false`。

切换后的实际拓扑（`rostopic info` 实测）：

```
/joy_teleop      ──▶ /cmd_vel_teleop, /joy_msg_teleop ──┐
/control_bridge  ──▶ /cmd_vel_web,    /joy_msg_web     ──┴─▶ /cmd_vel_mux ──▶ /cmd_vel, /joy_msg ──▶ /sim2real_master_node
```

- `/cmd_vel` 与 `/joy_msg` 的 publisher **只剩 `/cmd_vel_mux`**（唯一写入者成立）。
- `/cmd_vel` 稳定 10 Hz、静止时 `linear=(0,0,1.0)`、`angular=0`，与切换前一致。
- 生产话题 `wondermeet/robot/HT-004/control` 已订阅；用假平台发 `stop` 实测：`STOP session=... seq=1` → `session ended after STOP`。
- `move` 在 `state='init'` 下被拒：`move ignored, robot state='init' (need running)`。
- `state stand` 在 `init` 下被拒：`stand rejected in transient state 'init'`（未动）。

### 过程中发现并修复的问题

- `control_bridge` dry-run 与生产实例共用 MQTT client_id `HT-004-control`，互相顶下线，导致生产实例**静默收不到消息**。已改为 dry-run 使用 `HT-004-control-dryrun`；生产实例重启后立即恢复正常。
- 教训：MQTT 同 client_id 冲突时，paho 的 `is_connected()` 可能仍为 True，表现为"在线但收不到"，很难排查。多实例必须用不同 client_id。

### 遗留

- 冷启动后机器人 `state='init'`，`stand` 会被安全拒绝；而人工按 START 就是从这个状态起身。需要决定：是否允许 `stand` 从 `init` 放行（其余状态仍拒绝）。### Web 通道 `stand` 实测（16:53）

- 首次失败根因：仲裁器的 `conflict` 标志在 16:39 置位后再未复检（旧 `/joy_teleop` 已不在，但标志未清），导致 web 消息被静默丢弃。已修：`_tick` 每 5s 强制复检一次 single-writer，恢复后自动清除 `conflict`。
- 另发现：假平台复用同一 `session_id` 时，`state` 命令会被序号过滤丢弃（`stale state cmd seq=1`），测试需换新 session。
- 修复后实测（生产话题）：`state stand` → 桥 `pulse stand`（`/joy_msg` 上恰好一条 `lt=-1, rt=-1, start=1`）→ 状态 `init → standby`，`stand complete`，`/cmd_vel` 保持 `(0,0,1.0)` 零速。
- 结论：Web → 桥 → 仲裁器 → `/joy_msg` → sim2real 全链路打通，机器人已从 `init` 站起至 `standby`。