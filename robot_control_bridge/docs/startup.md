# 冷启动教程：从开机到平台可接管

适用：Mini Hi_Plus（HT-004），ROS1 Noetic，2026-11-30 实测流程。
目标：一条链路从零拉起 —— 步态底座 → 遥测 → 仲裁器 → 控制桥，最后平台可接管。

> 前提：`joy.yaml` 的两行话题名已经改过（`/cmd_vel_teleop`、`/joy_msg_teleop`），
> 且工作区已 `catkin_make --only-pkg-with-deps robot_control_bridge` 编译过一次。
> 没改过 / 没编译过，见 `deployment.md` 第 3、5 节。

---

## 0. 开机前检查

| 项 | 怎么确认 |
|---|---|
| 网络 | `ping 192.168.1.128`（Broker/平台） |
| 供电 | 电池 > 30%，`rostopic echo -n1 /battery_state` |
| 物理急停 | 手边可及，周围 2 米无人无物 |
| 手柄 | `/dev/input/js0` 存在，已配对 |
| token | `ls -l ~/.config/wondermeet/bridge_token`（600，≥32 字符） |

---

## 1. 环境变量（每个新终端都要执行一次）

```bash
source /opt/ros/noetic/setup.bash
source /home/hightorque/robot_mqtt_ws/devel/setup.bash
source /home/hightorque/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/hightorque/robot_mqtt_ws/src
export ROS_MASTER_URI=http://127.0.0.1:11311
```

> 顺序不能换：`sim2real/install/setup.bash` 会覆盖 `ROS_PACKAGE_PATH`，
> 必须在它之后把工作区 `src` 追加回来，否则 `roslaunch robot_control_bridge` 报
> `is neither a launch file in package`。

建议写进 `~/.bashrc` 末尾（只追加一次，避免重复 source 撑大 PATH）：

```bash
# WonderMeet control stack
source /opt/ros/noetic/setup.bash
source /home/hightorque/robot_mqtt_ws/devel/setup.bash
source /home/hightorque/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/hightorque/robot_mqtt_ws/src
```

---

## 2. 启动步态底座（终端 A，必须最先起）

> **一键方式**：第 2–5 步可以用 `robot_bringup` 合并成一条命令。
> 底座由系统自启，`robot_bringup.launch` 默认只补遥测 + 控制，并自动等底座就绪：
>
> ```bash
> roslaunch robot_bringup robot_bringup.launch
> ```
>
> 见 `robot_mqtt_ws/src/robot_bringup/docs/README.md`。下面分终端的方式适合排障。

```bash
roslaunch sim2real_master pi_plus_rknn.launch
```

这一条会带起：`roscore`、`sim2real_master_node`、`joy_node`、`joy_teleop`、
`humanoid_driver`、`robot_emergency_stop`、`lr_controller`、`yesense_imu`、
`livelybot_logger`、`power`、`oled`。

**启动 `joy_teleop` 时会读取 `joy.yaml`**，此时它的输出已经是
`/cmd_vel_teleop`、`/joy_msg_teleop`（不再是 `/cmd_vel`、`/joy_msg`）。

确认：

```bash
rosnode list | grep -E "sim2real_master|joy_teleop|humanoid_driver"
rostopic info /cmd_vel_teleop | head -3    # Publisher: /joy_teleop
```

> ⚠️ **重启后话题可能变回旧的**：`pi_plus_rknn.launch` 加载的是
> `$(find sim2real_master)/joy.yaml`，本机解析到 `install/share/` 那份。
> 如果 `rostopic info /cmd_vel_teleop` 报 `Unknown topic`，说明 install 那份没同步：
>
> ```bash
> cp -a /home/hightorque/sim2real/src/sim2real_master/joy.yaml \
>       /home/hightorque/sim2real/install/share/sim2real_master/joy.yaml
> source /opt/ros/noetic/setup.bash
> rosparam load /home/hightorque/sim2real/install/share/sim2real_master/joy.yaml
> rosnode kill /joy_teleop
> source /home/hightorque/sim2real/install/setup.bash   # 必须：否则 joy_teleop 加载不了 sim2real_msg
> rosrun joy_teleop joy_teleop.py
> ```
>
> 重启 `joy_teleop` 时**一定要先 source `sim2real/install/setup.bash`**，
> 否则日志会刷 `could not register topic for command mode_change: module sim2real_msg could not be loaded`。

> ⚠️ 冷启动后 `/sim2real_state_info` 可能**一帧都不发**（它只在状态变化时发布）。
> 这时控制桥的 `state` 是 `null`，平台发 move/stand 都会被拒。
> 用实体手柄触发一次状态（`LT+RT+START` 起立，或 `LB` 切一次行走/待机），
> 状态帧就会出来。见第 6 节验证。

---

## 3. 启动遥测桥（终端 B）

```bash
roslaunch robot_mqtt_bridge fsm_mqtt.launch
```

平台靠它判断设备在线（5 秒内必须有 `.../state`），**它不启动，平台不会允许接管**。
节点带 `respawn="true"`，挂了会自动重拉。

确认：

```bash
rosnode list | grep fsm_mqtt_bridge
tail -f ~/.ros/log/latest/fsm_mqtt_bridge-*.log | grep -i "connect\|publish"
```

---

## 4. 启动仲裁器（终端 C）

```bash
roslaunch robot_control_bridge cmd_vel_mux.launch output_enabled:=true
```

- `output_enabled:=true` 才会真正写 `/cmd_vel`、`/joy_msg`；
- 默认 `false` 只写 `_dryrun` 话题，用于排查。

确认：

```bash
rostopic info /cmd_vel | head -5     # Publisher 应只有 /cmd_vel_mux
```

如果打印 `single-writer violation`，说明还有别的节点在发 `/cmd_vel`
（多半是没重启 `joy_teleop`，它还在用旧配置）。

---

## 5. 启动控制桥（终端 D）

```bash
# 第一次部署或怀疑配置时，先干跑 30 秒：只验签不动作
roslaunch robot_control_bridge control_bridge.launch dry_run:=true

# 确认报文正常后，Ctrl-C，再正式起
roslaunch robot_control_bridge control_bridge.launch dry_run:=false
```

确认：

```bash
rostopic echo -n1 /control_bridge/status
# {"active":false,"dry_run":false,"mqtt":true,"seq":0,"session":null,"state":"standby"}
```

- `mqtt:true`：Broker 已连；
- `state`：机器人当前状态（`init/standing/standby/running/sitting/crouch`）；
- `state` 为 `null` → 回到第 2 节的手柄触发。

---

## 6. 启动后自检（30 秒）

```bash
cd /home/hightorque/robot_mqtt_ws/src/robot_control_bridge

python3 tools/ros_check.py              # 话题/pub/sub、消息导入、token
python3 tools/connectivity_check.py --duration 10   # 只订阅，不发布
rostopic echo -n1 /control_bridge/status
```

期望：`/cmd_vel` 的 publisher 只有 `/cmd_vel_mux`；
`/joy_msg` 的 publisher 只有 `/cmd_vel_mux`；
`/cmd_vel_teleop`、`/joy_msg_teleop` 的 publisher 是 `/joy_teleop`。

**手柄回归**（确认仲裁器没把柄截断）：推左摇杆前进 → 机器人走；松开 → 停。
Web 静默 0.5 秒后手柄应自动恢复。

**状态触发**（如果 `state` 是 null）：
在手柄上按 `LT+RT+START` 起立，等 2 秒，再看 `/control_bridge/status`，
应变成 `standby`。

---

## 7. 平台联调

1. 平台打开设备控制台 → "开始接管"；
2. `GET /api/v1/robots/{id}/control` 确认 `enabled/channel_connected/online` 全为 true；
3. 点"站立" → `state` 变 `standby`；
4. 点"解锁" → `state` 变 `running`；
5. 按住 W/A/S/D/Q/E → 对应运动，松手 800ms 停；
6. 点"锁定" → 回 `standby`；"蹲下" → `crouch`。

---

## 8. 一键启动脚本（可选）

保存为 `~/start_control_stack.sh`（**注意最后两个进程用 `setsid` 放后台**）：

```bash
#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /home/hightorque/robot_mqtt_ws/devel/setup.bash
source /home/hightorque/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/hightorque/robot_mqtt_ws/src

# 底座（已在跑则跳过）
if ! rosnode list 2>/dev/null | grep -q sim2real_master_node; then
  setsid nohup roslaunch sim2real_master pi_plus_rknn.launch > /tmp/sim2real.out 2>&1 &
  sleep 12
fi

# 遥测
rosnode list 2>/dev/null | grep -q fsm_mqtt_bridge || \
  setsid nohup roslaunch robot_mqtt_bridge fsm_mqtt.launch > /tmp/telemetry.out 2>&1 &

# 仲裁器
rosnode list 2>/dev/null | grep -q cmd_vel_mux || \
  setsid nohup roslaunch robot_control_bridge cmd_vel_mux.launch output_enabled:=true > /tmp/mux.out 2>&1 &
sleep 2

# 控制桥
rosnode list 2>/dev/null | grep -q control_bridge || \
  setsid nohup roslaunch robot_control_bridge control_bridge.launch dry_run:=false > /tmp/control_bridge.out 2>&1 &
sleep 2

rostopic echo -n1 /control_bridge/status
```

> 不要用 `pkill -f 脚本名` 停进程，会匹配到自己的 shell；用 `rosnode kill /节点名`。

---

## 9. 关闭顺序（与启动相反）

```bash
# 一键停（只停新增的三个节点，步态底座保持）
/home/hightorque/robot_mqtt_ws/src/robot_control_bridge/tools/stop_stack.sh

# 手工等价操作
rosnode kill /control_bridge
rosnode kill /cmd_vel_mux
rosnode kill /fsm_mqtt_bridge
# 底座在终端 A 里 Ctrl-C
```

先停控制桥，保证没有残留的 move 意图；`/cmd_vel` 在无人发布 0.5 秒后由 mux 归零。

---

## 10. 冷启动常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `Cannot locate node of type [robot_mqtt_bridge.py]` | 遥测脚本丢了可执行位（拷贝/还原后常见） | `chmod +x ~/robot_mqtt_ws/src/robot_mqtt_ws/scripts/robot_mqtt_bridge.py` |
| `roslaunch` 说找不到 launch 文件 | `ROS_PACKAGE_PATH` 被 sim2real setup 覆盖 | 按第 1 节顺序重新 source |
| 启动后 `/control_bridge/status` 里 `state: null` | `/sim2real_state_info` 冷启动不发帧 | 手柄触发一次状态切换（LT+RT+START） |
| `/cmd_vel` 有两个 publisher | `joy_teleop` 还连着旧配置 | 重启 `joy_teleop`（第 5 节 deployment.md） |
| mux 日志 `web control disabled` | 同上的单写者冲突 | 冲突消失后 5 秒内自动恢复 |
| 桥 `mqtt:false` | Broker 地址/token/网络 | 用 `connectivity_check.py` 定位 |
| 平台显示离线 | 遥测桥没起 | `roslaunch robot_mqtt_bridge fsm_mqtt.launch` |
| 节点重名被踢 | 两个实例用同一 `__name` | 先 `rosnode kill` 旧的，再起新的 |
