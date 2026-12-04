# robot_mqtt_ws — Mini Pi 分支

高拓 Mini Pi（12 自由度、STM32H730、lubancat 主控、ROS 1 Noetic）的 WonderMeet 机器人控制/遥测栈。

本分支由 [robot_mqtt_ws](https://github.com/YiXiaoZY/robot_mqtt_ws) 的 `main`（Mini Hi_Plus 适配版）改造而来：
**只保留“正常控制 + 四个状态量”**，去掉了群控和 dance-1 编排动作。

## 能做什么

| 能力 | 说明 |
| --- | --- |
| 运动控制 | 平台经 MQTT 下发六向运动（前进/后退/左移/右移/左转/右转）+ 停车 |
| 四个状态量（姿态） | `stand` 站立、`unlock` 解锁、`lock` 锁定、`crouch` 蹲下 |
| 四个状态量（遥测） | 电量、电压、电流、电池温度，每秒上报平台 |
| 安全 | 报文 HMAC 验签、TTL 过期拒绝、停车即零速、`/cmd_vel` 单写者、看门狗兜底零速 |

**没有**：群控（`group-` 会话、turn_left/turn_right 编队）、`dance-1` 动作、手柄组合键触发。

## 架构

```
平台 ──MQTT control──> control_bridge ──/cmd_vel_web──┐
  │                        │  └──────/joy_msg_web───┐  │
  │                        └── 验签/限流/会话/看门狗    │  │
  │                                                   ▼  ▼
  └──MQTT state──<── robot_mqtt_bridge           cmd_vel_mux  ← /joy_teleop（手柄输入）
                      ▲                            │  │
      /fsm_state、四个电池话题、/diagnostics         ▼  ▼
                                            /cmd_vel  /joy_msg
                                                  │  │
                                          sim2real_master_node ──> 12 个关节控制器
```

- `cmd_vel_mux` 是 `/cmd_vel` 与 `/joy_msg` 的**唯一写入者**：平台侧（web）和手柄侧（teleop）在这里合流。
- Mini Pi 的底座没有 `/sim2real_state_info`，运行态只看 `/fsm_state`；四个姿态动作发出去**没有回读校验**，结果以现场观察为准。
- 四个姿态动作走 `/joy_msg` 的按键脉冲，等价于原厂手柄操作（站立=`start`，解锁/锁定=`lb`×2，蹲下=`rb`）。

## 目录

```
src/
├── robot_bringup/          # 总启动、systemd、移植工具（预检/打包/joy.yaml 改造）
├── robot_control_bridge/   # cmd_vel_mux + control_bridge（MQTT 控制）
└── robot_mqtt_ws/          # robot_mqtt_bridge（MQTT 遥测，包名 robot_mqtt_bridge）
```

## 快速开始（Mini Pi 本机）

前提：底盘已装好原厂 `sim2real_master`（`~/install`），且 `roslaunch sim2real_master joy_control_pi.launch` 能正常跑。

```bash
# 0) 预检：机型/joy.yaml/token/broker/话题
~/robot_mqtt_ws/src/robot_bringup/tools/port_preflight.sh HT-001

# 1) 部署代码（默认部署目录 /home/hightorque/robot_mqtt_ws）
mkdir -p ~/robot_mqtt_ws/src
cp -a <本仓库>/* ~/robot_mqtt_ws/src/

# 2) 改厂商 joy.yaml：让 joy_teleop 输出到 mux 的输入话题
#    cmd_vel -> /cmd_vel_teleop，/joy_msg -> /joy_msg_teleop
~/robot_mqtt_ws/src/robot_bringup/tools/patch_joy_yaml.sh
#    然后重启底座（joy_teleop 只在启动时读一次参数）

# 3) 改设备号/模型（每台机器人唯一）
sed -i 's/HT-001/HT-005/' ~/robot_mqtt_ws/src/*/config/*.yaml

# 4) token（向平台要，600 权限，≥32 字符）
install -m 600 <token> ~/.config/wondermeet/bridge_token

# 5) 编译
cd ~/robot_mqtt_ws && catkin_make -j4

# 6) 先干跑（不动车），确认报文与状态门控
source devel/setup.bash
roslaunch robot_bringup control.launch dry_run:=true output_enabled:=false

# 7) 正式接管
roslaunch robot_bringup robot_bringup.launch base:=false dry_run:=false output_enabled:=true
```

> `base:=false`：底座已由桌面自启脚本拉起，不要再启动第二份 `sim2real_master`。

自检：`src/robot_bringup/tools/bringup_check.sh`（节点/话题/四个电池量/零速输出）。

开机自启（headless）：`src/robot_bringup/systemd/*.service`，见 `src/robot_control_bridge/docs/startup.md`。

## MQTT 契约

- 控制（订阅）：`wondermeet/robot/<设备号>/control`，外层 `{payload, signature}`（HMAC-SHA256）。
- 遥测（发布）：`wondermeet/robot/<设备号>/state`，QoS 1，1 Hz，外层同样签名。
- `schema=wondermeet.control.v1` / `wondermeet.hightorque.v1`，`brand=hightorque`，`model=Mini Pi`。
- `command.action ∈ {move, state, stop}`：
  - `move`：`direction`（六向）+ `speed="default"`，TTL 800 ms，超时零速；
  - `state`：`state ∈ {stand, unlock, lock, crouch}`，TTL 30 s；
  - `stop`：最高优先级，立即零速并清空排队中的姿态动作。
- 遥测 `state` 字段：`battery_percent / battery_voltage / battery_current / battery_temperature`、
  `operating_state`（`/fsm_state` 中文名）、`health_status`、`faults`。

## 与 main 分支（Mini Hi_Plus）的差异

| 项 | main（Plus） | 本分支（Mini Pi） |
| --- | --- | --- |
| 底座 launch | `pi_plus_rknn.launch` | `joy_control_pi.launch` |
| 运行态来源 | `/sim2real_state_info` + `/fsm_state` 兜底 | 仅 `/fsm_state`（无 state_info 话题） |
| 姿态动作校验 | 等 state_info 回读确认 | 发脉冲后静默 0.6 s，无回读（Mini Pi 不提供） |
| 群控 | `group-` 会话、只放行转向 | 删除 |
| dance-1 | 支持（需 `~/action_library`） | 删除（Mini Pi 无动作库） |
| 遥测状态名 | state_info 中文 + fsm 兜底 | 仅 fsm 中文名 |
| joy.yaml | src + install 两份 | 仅 install 一份（`/home/hightorque/install/share/sim2real_master/joy.yaml`） |

## 安全提示

- 第一次上电务必 `dry_run:=true output_enabled:=false`，只发不动的验证路径。
- 姿态动作没有回读校验：确认机器人周围 1 m 无人、站在平整地面再下发 `stand/unlock/crouch`。
- 平台断连、TTL 过期、`/cmd_vel` 被第三方占用时一律零速（fail-closed）。
- `/cmd_vel` 单写者检查失败会暂停转发并在日志里打 `conflict`，先查清谁在发 `/cmd_vel` 再处理。
