# 移植到新机器（Mini Pi 版）

本分支只面向**高拓 Mini Pi**（12 自由度、STM32H730、lubancat、ROS 1 Noetic）。
把同一份代码搬到一个新的 Mini Pi 需要改的只有 5 个值 + 1 个厂商文件。

## 一、先搞清楚“要不要移植清单外的改动”

| 项 | Mini Pi | Mini Hi_Plus（main 分支） |
| --- | --- | --- |
| 底座 launch | `joy_control_pi.launch` | `pi_plus_rknn.launch` |
| 厂商空间 | `~/install` | `~/sim2real/install` |
| `/sim2real_state_info` | **不存在** | 有 |
| joy.yaml | 只有 install 里一份 | src + install 两份 |
| 姿态动作回读校验 | 无 | 有 |
| 群控 / dance-1 | 已删 | 有 |

如果你手上的机器是 Plus，请回到 `main` 分支，不要用本分支。

## 二、必须改的 5 个值

| # | 文件 | 键 | 说明 |
| --- | --- | --- | --- |
| 1 | `robot_control_bridge/config/control_bridge.yaml` | `device_number` | 平台分配的设备号，如 `HT-005` |
| 2 | `robot_mqtt_ws/config/hightorque.yaml` | `device_number` | 必须与上面一致 |
| 3 | `robot_mqtt_ws/config/hightorque.yaml` | `source_ip` | 本机在机器人内网的 IP |
| 4 | 两份配置 | `model` | 固定 `Mini Pi`（平台按此匹配） |
| 5 | 两份配置 | `mqtt.host` / `mqtt.port`、`token_file` | 生产 broker 与 token 路径 |

另外 token 本身不放仓库，单独装：

```bash
install -m 600 <token> ~/.config/wondermeet/bridge_token
```

## 三、必须改的厂商文件：joy.yaml

Mini Pi 上只有 `~/install/share/sim2real_master/joy.yaml` 这一份。把输出话题改成 mux 的输入名：

```
teleop.walk.topic_name:        cmd_vel  -> /cmd_vel_teleop
teleop.mode_change.topic_name: /joy_msg -> /joy_msg_teleop
```

用脚本改（带备份与校验）：

```bash
src/robot_bringup/tools/patch_joy_yaml.sh           # 改
src/robot_bringup/tools/patch_joy_yaml.sh --check   # 只检查
src/robot_bringup/tools/patch_joy_yaml.sh --revert  # 还原
```

**必须重启底座**：`joy_teleop` 只在节点启动时读一次 `teleop` 参数，热改无效。

为什么不能对 `include` 做 remap：`sim2real_master_node` 订阅的正是 `cmd_vel` 和 `joy_msg`，
remap 会把订阅一起改掉，底座就再也收不到指令了。

## 四、编译与验证

```bash
cd ~/robot_mqtt_ws
source /opt/ros/noetic/setup.bash
source ~/install/setup.bash
catkin_make -j4
source devel/setup.bash
```

单测（纯协议层，不需要 ROS）：

```bash
python3 -m unittest discover -s src/robot_control_bridge/test -p 'test_*.py' -v
```

联调顺序见 `robot_control_bridge/docs/deployment.md` 的阶段 3/4。

## 五、常见坑

1. **`/cmd_vel` 有两个发布者**（mux 还没接管时手柄在发）：mux 会暂停转发，
   日志出现 `conflict`。按第三节改 joy.yaml 并重启底座即可。
2. **`sim2real_msg` 导入失败**：`/home/hightorque/install/lib/python3/dist-packages` 不在
   `PYTHONPATH`。`source ~/install/setup.bash` 之后应该自动有；systemd 单元里是显式 export 的。
3. **姿态动作没反应**：先 `rostopic info /joy_msg` 确认发布者是 `cmd_vel_mux`，
   再 `rostopic echo /joy_msg_teleop` 看手柄是否有数据（`/joy_node` 要能打开 `/dev/input/js0`）。
4. **遥测里 `operating_state` 一直是“初始化”**：`/fsm_state` 没数据或超过 3 s 未更新，桥会不发或标记 stale。
5. **时间不同步导致全部 `expired`**：`timedatectl` 看 NTP；平台与本机时钟偏差 >1 s 会持续告警。
6. **开机自启抢不到 master**：底座由桌面自启拉起，systemd 单元用 `roslaunch --wait` 等它；
   不要在 systemd 里也起 `sim2real_master`。

## 六、搬到另一台 Mini Pi

```bash
# 源机
src/robot_bringup/tools/pack_workspace.sh /tmp HT-005

# 目标机
scp /tmp/wondermeet_robot_HT-005_*.tar.gz hightorque@<IP>:/tmp/
ssh hightorque@<IP>
mkdir -p ~/robot_mqtt_ws && tar xzf /tmp/wondermeet_robot_HT-005_*.tar.gz -C ~/robot_mqtt_ws --strip-components=1
~/robot_mqtt_ws/robot_mqtt_ws/src/robot_bringup/tools/port_preflight.sh HT-005
```

`extras/joy.yaml` 若已改造，可直接覆盖目标机的 install 那份（先备份）。
