# robot_bringup

WonderMeet 机器人控制链路启动包（Mini Hi / Mini Pi，ROS1 Noetic）。

**默认只补「遥测 + 仲裁器 + 控制桥」——步态底座由系统自动启动，这里不碰。**

```
robot_bringup.launch
├── telemetry.launch  遥测桥（robot_mqtt_bridge/fsm_mqtt.launch）
└── control.launch    仲裁器 cmd_vel_mux  →  控制桥 control_bridge
                     （先 wait_for_base.sh 等底座就绪）
```

## 启动

```bash
# 环境（每个新终端都要）
source /opt/ros/noetic/setup.bash
source ~/robot_mqtt_ws/devel/setup.bash
source ~/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/robot_mqtt_ws/src

# 日常就用这一条：底座已在跑，只补遥测 + 控制
roslaunch robot_bringup robot_bringup.launch
```

`control.launch` 里的 `wait_for_base.sh` 会先等两个条件，满足才启动节点：

1. `/sim2real_master_node` 已注册；
2. `/cmd_vel_teleop` 已有 `/joy_teleop` 这个 publisher（说明 `joy.yaml` 已生效）。

最长等 60 秒；超时只告警、不阻塞（底座异常时至少能起控制链路排障）。

## 常用变体

```bash
# 系统没自动起底座，手动带起来
roslaunch robot_bringup robot_bringup.launch base:=true

# 干跑：只验签、不动电机
roslaunch robot_bringup robot_bringup.launch dry_run:=true

# 只补控制、不起遥测
roslaunch robot_bringup robot_bringup.launch telemetry:=false

# 只想用手柄，不接管
roslaunch robot_bringup robot_bringup.launch telemetry:=false control:=false
```

## 参数

| arg | 默认 | 说明 |
|---|---|---|
| `base` | `false` | `true` = 由本 launch 拉起 sim2real_master（平时不需要） |
| `telemetry` | `true` | 遥测桥（平台靠它判断 online） |
| `control` | `true` | 仲裁器 + 控制桥 |
| `dry_run` | `false` | `true` = 只验签、不动作 |
| `output_enabled` | `true` | mux 是否真正写 `/cmd_vel`、`/joy_msg` |

## 自检

```bash
# 等 10 秒后逐项检查节点/话题/零速/状态
~/robot_mqtt_ws/src/robot_bringup/tools/bringup_check.sh 10
```

## 停止

```bash
# Ctrl-C 整个 launch（推荐）
# 或只停控制三件套（底座保持）：
~/robot_mqtt_ws/src/robot_bringup/tools/stop_all.sh
```

## 前置条件

1. 底座已由系统自动启动（`/sim2real_master_node`、`/joy_teleop` 在线）；
2. `sim2real/install/share/sim2real_master/joy.yaml` 两行已改成
   `/cmd_vel_teleop`、`/joy_msg_teleop`（launch 解析 `$(find sim2real_master)`
   指向 install 目录，只改 `src/` 那份重启后会失效）；
3. `~/.config/wondermeet/bridge_token` 存在（600，≥32 字符）。

## 已知限制

- 控制类节点 `respawn=false`：崩了需人工确认现场后再起，避免平台误判链路恢复；
  遥测桥仍是 `respawn=true`（只读，重启无风险）。
- `wait_for_base.sh` 只判定"底座在跑"，不判定机器人姿态；姿态由平台侧
  "站立/解锁"按钮驱动。
- 不负责开机自启；需要的话用 systemd 跑这一条 `roslaunch`（见
  `robot_control_bridge/docs/deployment.md` 第 11 节）。
## 移植到另一台同型号机器人

完整流程见 [`docs/porting.md`](porting.md)（预检 → 打包 → 编译 → 逐机配置 → 启动 → 验收 → 回滚），
配套两个脚本：

```bash
tools/port_preflight.sh HT-005    # 目标机上跑：只读预检
tools/pack_workspace.sh /tmp HT-005   # 源机上跑：生成约 80 KB 的移植包
```

开机自启单元放在 [`systemd/`](../systemd/)：`robot-telemetry.service`（遥测，`Restart=always`，并在开机时负责拉起 rosmaster）、
`robot-control-bridge.service`（控制，`ExecStartPre` 等 master + `roslaunch --wait`，`Restart=on-failure`/20s、5 分钟内最多 3 次，崩多了要人工确认现场）。