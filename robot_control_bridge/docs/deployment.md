# 部署（Mini Pi）

适用：高拓 Mini Pi，12 自由度，`STM32H730`，`lubancat` 主控，ROS 1 Noetic，Python 3.8。

目标机路径约定（与原厂一致）：

| 用途 | 路径 |
| --- | --- |
| 原厂底座 | `~/install`（`source ~/install/setup.bash`） |
| 本工作区 | `~/robot_mqtt_ws`（源码在 `~/robot_mqtt_ws/src`） |
| 原厂 joy.yaml | `~/install/share/sim2real_master/joy.yaml`（Mini Pi 只有这一份） |
| token | `~/.config/wondermeet/bridge_token`（600，≥32 字符） |
| 日志 | `~/logs/robot-control.log`、`~/logs/robot-telemetry.log` |

> 与原 `main`（Plus）文档最大的不同：Plus 有两份 joy.yaml（`~/sim2real/src/...` 与 install），
> Mini Pi 的源码树里没有 `sim2real_master` 包，**只有 install 里那一份**，改它就够，改完必须重启底座。

## 阶段 0：预检（只读，不动车）

```bash
scp -r <本仓库> hightorque@<IP>:/tmp/robot_mqtt_ws_src
ssh hightorque@<IP>
/tmp/robot_mqtt_ws_src/robot_bringup/tools/port_preflight.sh <设备号>
```

检查项：ROS 环境、`sim2real_msg` 可导入、`joy_control_pi.launch` 存在、joy.yaml 是否已改造、
`/fsm_state` 与四个电池话题、token、broker 可达、NTP、旧工作区残留、`systemd --user`。

有 FAIL 先补齐；只有 WARN 可以继续。

## 阶段 1：安装代码

```bash
mkdir -p ~/robot_mqtt_ws/src
cp -a /tmp/robot_mqtt_ws_src/* ~/robot_mqtt_ws/src/
cd ~/robot_mqtt_ws && catkin_make -j4
```

编译应看到三个包：`robot_bringup`、`robot_control_bridge`、`robot_mqtt_bridge`。

## 阶段 2：改三类配置（每台机唯一）

1) **设备号**：`~/robot_mqtt_ws/src/robot_control_bridge/config/control_bridge.yaml` 的 `device_number`，
   和 `~/robot_mqtt_ws/src/robot_mqtt_ws/config/hightorque.yaml` 的 `device_number`，两处必须一致。

2) **joy.yaml**（关键一步）：

```bash
~/robot_mqtt_ws/src/robot_bringup/tools/patch_joy_yaml.sh
# teleop.walk.topic_name:        cmd_vel   -> /cmd_vel_teleop
# teleop.mode_change.topic_name: /joy_msg  -> /joy_msg_teleop
# 然后重启底座（关掉 sim2real_install_pi.sh 的终端，重跑）
```

不改造的后果：`cmd_vel_mux` 发现 `/cmd_vel` 已有 `/joy_teleop` 发布者，按单写者规则**暂停转发**，
平台下发的运动全部不生效（日志 `conflict`）。

3) **token**：

```bash
install -m 600 <平台给的 token> ~/.config/wondermeet/bridge_token
```

## 阶段 3：编译（已在上一步）与干跑

```bash
cd ~/robot_mqtt_ws
source /opt/ros/noetic/setup.bash
source ~/install/setup.bash
source devel/setup.bash

# 干跑：不发 /cmd_vel，只发 dry-run 话题（/cmd_vel_mux_dryrun 等）
roslaunch robot_bringup control.launch dry_run:=true output_enabled:=false
```

另开终端观察：

```bash
rostopic echo /control_bridge/status     # active/mqtt/state/fsm/rejects
rostopic echo -n1 /cmd_vel_mux_dryrun    # linear.z 应为 1.0
```

平台下发 `move forward` 时状态里 `seq` 递增、`motion` 变 `web`；下发 `stop` 立即回零。

## 阶段 4：正式接管

```bash
roslaunch robot_bringup robot_bringup.launch base:=false dry_run:=false output_enabled:=true
```

`base:=false`：底座已由桌面自启（`sim2real_install_pi.sh` → `joy_control_pi.launch`）拉起。
只有全新机器、底座没跑时才用 `base:=true`。

验收顺序（务必按此顺序，一次只做一件事）：

1. `rostopic echo /cmd_vel`：`linear.z: 1.0`，静止时线速度全 0。
2. 平台发 `move forward` → 机器人缓慢前进；松手/TTL 到期 → 自动零速。
3. 平台发 `stop` → 立即停。
4. 机器人站立时发 `unlock` → 进入 walking（`/fsm_state` 变 5/6/7）。
5. 发 `crouch` → 蹲下；发 `stand` → 站起；`lock` → 回站立态（锁定行走）。
6. 平台看遥测：电压/电流/电量/温度每秒刷新，设备号与 model 为 `Mini Pi`。

### 怎么确认动作真的做了（Mini Pi 没有状态回执）

`/fsm_state` 在这台机器上几乎恒为 5（`EXEC_DEFAULT`），**不能**用它判断站立/蹲下是否生效。
可靠的办法是看小腿和髋关节的实际角度（`pos`，单位 rad）：

```bash
for j in L_calf R_calf L_hip_pitch; do
  printf "%-12s %s\n" "$j" "$(rostopic echo -n1 /livelybot_real_real/${j}_controller/state | head -1)"
done
```

实测参考值（Mini Pi 站立姿态）：

| 关节 | 站立 | 蹲下 |
| --- | --- | --- |
| `L_calf` | -0.658 | -2.206 |
| `R_calf` | 0.665 | 2.202 |
| `L_hip_pitch` | -0.254 | -1.774 |

发 `crouch` 后小腿角度绝对值明显变大、发 `stand` 后回到表里“站立”列，就说明脉冲真的被底座消化了。

## 阶段 5：开机自启（可选，headless）

只有“机器人开机就要能被平台控制”时才需要：

```bash
loginctl enable-linger $USER
# systemd 在拉起进程之前就要打开日志文件，所以 ~/logs 必须先存在
# （单元里的 ExecStartPre mkdir 太晚，救不了 StandardOutput）。不在系统里，
# 服务会以 209/STDOUT 反复失败。
mkdir -p ~/logs
systemctl --user daemon-reload
systemctl --user enable --now robot-telemetry.service
systemctl --user enable --now robot-control-bridge.service
journalctl --user -u robot-control-bridge -f
```

前提：底座必须已由别的方式拉起（systemd 单元不负责 `sim2real_master`，否则会和桌面自启抢 `11311`）。

## 排障

| 现象 | 查什么 |
| --- | --- |
| `/control_bridge/status` 里 `mqtt:false` | broker/token；`tools/mqtt_monitor.py --device <设备号>` |
| 平台发指令 `rejects` 涨 | 验签失败/型号不符 `bad_model`/TTL 过期，看 `~/.ros/log/latest/control_bridge-*.log` |
| 小车不动但 `motion:web` | `/cmd_vel` 是否只有 `cmd_vel_mux` 一个发布者；mux 日志有没有 `conflict` |
| 姿态动作没反应 | `/joy_msg` 是否有 `cmd_vel_mux` 发布；`/joy_msg_teleop` 是否被 joy.yaml 改造过 |
| 遥测不动 | `rostopic hz /battery_level`；`~/logs/robot-telemetry.log` |
| 开机没起来 | `systemctl --user status robot-control-bridge`；`linger` 是否开 |
