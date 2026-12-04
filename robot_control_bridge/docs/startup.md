# 启动顺序与开机自启（Mini Pi）

## 正常启动顺序

Mini Pi 上跑着两套东西，必须按这个顺序：

```
1. 原厂底座           sim2real_master（桌面自启）
   └─ sim2real_install_pi.sh -> roslaunch sim2real_master joy_control_pi.launch
      拉起：sim2real_master_node、joy_node、joy_teleop、4 个 lr_controller、
            power_node、oled、yesense_imu、rosbridge_websocket

2. 本工作区遥测       robot_mqtt_bridge（只读，随时可起）
   └─ roslaunch robot_mqtt_bridge fsm_mqtt.launch

3. 本工作区控制       cmd_vel_mux + control_bridge（依赖底座话题）
   └─ roslaunch robot_bringup control.launch
      自带 wait_for_base.sh：等 /sim2real_master_node 与 /cmd_vel_teleop 就绪再起
```

一条命令起 2+3（底座已在跑时）：

```bash
roslaunch robot_bringup robot_bringup.launch base:=false
```

## 三个入口怎么选

| 入口 | 起什么 | 什么时候用 |
| --- | --- | --- |
| `robot_bringup.launch base:=false` | 遥测 + 控制 | 日常 / systemd |
| `robot_bringup.launch base:=true` | 底座 + 遥测 + 控制 | 全新机器、底座没跑；会和桌面自启抢 11311 |
| `control.launch` / `telemetry.launch` | 只起其中一半 | 排障、单独验证 |

## 为什么底座不在 systemd 里

- 原厂自启走桌面（`~/.config/autostart/pi plus newTraj.desktop` → `sim2real_install_pi.sh`），
  会在用户的图形会话里开 `gnome-terminal`，systemd 抢不到也不该抢。
- 两套都启动 `roslaunch` 会抢 `11311`，后者报
  `Unable to start XML-RPC server, port 11311 is already in use` 并退出。
- 所以 `robot-control-bridge.service` 用 `roslaunch --wait`：只加入已存在的 master，绝不自己起一个。

headless 部署（没有桌面自启）时，先手工 `roslaunch sim2real_master joy_control_pi.launch`
（或自己给它写一个 systemd 单元），再 enable 本工作区的两个单元。

## 开机自启（headless）

```bash
loginctl enable-linger $USER           # 不开的话，用户服务随登录会话一起退出
systemctl --user daemon-reload
systemctl --user enable --now robot-telemetry.service
systemctl --user enable --now robot-control-bridge.service
systemctl --user status robot-control-bridge
```

单元里的路径是按 Mini Pi 写死的（`~/install`，`~/robot_mqtt_ws`），换机器要改：

```bash
grep -n 'home/hightorque' src/robot_bringup/systemd/*.service
```

## 停

```bash
# 停本工作区（不动底座）
pkill -f 'roslaunch robot_bringup' || true
pkill -f 'roslaunch robot_mqtt_bridge' || true

# systemd 方式
systemctl --user stop robot-control-bridge robot-telemetry
```

> 别用 `kill -9`：`control_bridge` 的 `shutdown` 会补发 3 条零速 Twist，强杀会跳过这一步。
> 正常 `Ctrl-C` 或 `SIGTERM` 都会走零速收尾。

## 自启后确认

```bash
source /opt/ros/noetic/setup.bash
rosnode list | grep -E 'cmd_vel_mux|control_bridge|fsm_mqtt_bridge'
rostopic echo -n1 /control_bridge/status
rostopic echo -n1 /cmd_vel          # linear.z 1.0，线速度 0
```

`~/logs/robot-control.log` 里应出现 `control bridge: connected mqtt://192.168.1.128:1883`。
