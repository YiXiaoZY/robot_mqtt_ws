# 移植部署指南：把 `robot_mqtt_ws` 搬到另一台同型号机器人

适用对象：与 **Mini Hi_Plus（robot_type `S-12L8A0G2H0W`，本机 HT-004）** 同型号、同厂商镜像的机器人。
目标：新机上从零到「平台在线 + 可接管 + 手柄组合键可触发 dance-1」，全程可回滚。

> 本文是**移植总纲**。三份细节文档仍然有效，遇到具体问题按它们查：
> - `robot_bringup/docs/README.md` —— 启动入口与参数
> - `robot_control_bridge/docs/deployment.md` —— 控制协议 v1 的原理/速度死区/回滚
> - `robot_control_bridge/docs/dance1.md` —— dance-1 的接口表、验收表、逆向结论

---

## 0. 一张图看清"要搬什么"

```text
                    ┌──────────── 新机（目标机） ────────────┐
 本机打包 ──tar──>  │ ~/robot_mqtt_ws/        三个 ROS 包      │
                    │ ~/sim2real/…/joy.yaml   改两行话题       │
                    │ ~/.config/wondermeet/bridge_token  600  │
                    │ ~/.config/systemd/user/*.service        │
                    └─────────────────────────────────────────┘
```

| 内容 | 位置 | 搬法 | 备注 |
|---|---|---|---|
| 三个 ROS 包（`robot_bringup`/`robot_control_bridge`/`robot_mqtt_bridge`） | `~/robot_mqtt_ws/src/` | `pack_workspace.sh` 打 tar | **不搬** `build/`、`devel/`、`__pycache__` |
| 改造过的 `joy.yaml` | `~/sim2real/{src,install}/…` | 包内 `extras/joy.yaml` | 两份都要覆盖 |
| token | `~/.config/wondermeet/bridge_token` | **单独传**，不进出口包 | 600 权限，≥32 字符 |
| systemd 单元 | `~/.config/systemd/user/` | 包内 `extras/systemd/` | 见第 6 节 |
| 平台登记 | 平台侧 | 运维操作 | `device_number` 必须与此处一致 |
| 厂商底座（sim2real/动作库/音频） | `~/sim2real`、`~/action_library`、`~/audio` | **不搬**，目标机自带 | 用预检脚本确认 |

**不需要也不应该搬的**：`build/`、`devel/`（含本机绝对路径与 `.pyc`）、任何 `*.bak.*` 备份、token 之外的环境变量文件。

---

## 1. 目标机必须满足的前提

同型号机器人 + 同厂商镜像，逐项确认（第 3 节有脚本一键检查）：

| # | 项 | 判据 |
|---|---|---|
| 1 | Ubuntu 20.04 + ROS Noetic | `lsb_release -ds`；`echo $ROS_DISTRO` = `noetic` |
| 2 | Python 3.8 + `python3-paho-mqtt` | `python3 -V`；`python3 -c "import paho.mqtt.client"` |
| 3 | 厂商底座可跑 | `rospack find sim2real_master`；`~/sim2real/install/lib/sim2real_master/sim2real_master_node` 存在 |
| 4 | `sim2real_msg` 可导入 | `python3 -c "from sim2real_msg.msg import Joy, StateInfo"` |
| 5 | 动作库与音频 | `~/action_library/policy/byd_bb/`、`~/audio/BB_kangrao.wav` |
| 6 | 底座自启 | `~/.config/autostart/Pi_plus_start.desktop` → `~/sim2real/sim2real.sh` |
| 7 | Broker 可达 | `192.168.1.128:1883` |
| 8 | 时间同步 | `timedatectl` 里 `NTPSynchronized=yes`（TTL 校验依赖） |

底座自启链（目标机若无，照抄本机即可）：

```text
~/.config/autostart/Pi_plus_start.desktop
  Exec=/home/hightorque/sim2real/sim2real.sh
    └─ gnome-terminal → source ./install/setup.bash
                        roslaunch sim2real_master pi_plus_rknn.launch
```

它带起 `roscore`、`joy_node`、`joy_teleop`、`humanoid_driver`、`sim2real_master_node`、
`robot_emergency_stop`（LT+RT+Xbox 硬断电）等。**本工作区不重复启动这些节点。**

---

## 2. 参数总览：换机会变的只有 5 个数

| 参数 | 出现位置 | 说明 |
|---|---|---|
| `device_number` | `src/robot_mqtt_ws/config/hightorque.yaml`、`src/robot_control_bridge/config/control_bridge.yaml` | 平台登记号，如 `HT-005`；**两台机不能相同**（MQTT client_id 会互踢） |
| `source_ip` | `src/robot_mqtt_ws/config/hightorque.yaml` | 新机局域网 IP |
| `model` | 同上两处 | 与平台登记一致（`Mini Hi_Plus`） |
| `mqtt.host/port` | `src/robot_control_bridge/config/control_bridge.yaml` | 同平台则不用改 |
| token | `~/.config/wondermeet/bridge_token` | 平台为该机签发的 HMAC token |

`mqtt.client_id` 不是配置项，而是派生值，**不需要手改**：

```text
遥测桥: <device_number>-telemetry
控制桥: <device_number>-control        （dry_run 时 <device_number>-control-dryrun）
```

> ⚠️ 若两台机 `device_number` 相同 → 同一个 client_id 抢同一条 MQTT 连接，表现是
> "两台机轮流掉线、平台状态闪烁"。这是移植最容易犯的错。

---

## 3. 步骤 A：目标机预检（只读）

在**新机**上，把本包拷过去的 `tools/port_preflight.sh` 跑一遍（脚本随包走，
也可以先从本机 `scp` 单个文件过去）：

```bash
cd ~/robot_mqtt_ws/src/robot_bringup/tools 2>/dev/null || true
# 若工作区还没到位，先把脚本单独拷过去：scp 到 /tmp 再跑
bash /tmp/port_preflight.sh HT-005
```

检查内容：OS/ROS/Python/paho、sim2real 与 `sim2real_msg`、`joy.yaml` 两份是否已改、
`byd_bb` 动作库与音频、`custom_action.yaml` 里 `byd_bb <- lt+rt+dpu`、token 权限与长度、
Broker 可达、NTP、是否已有旧工作区、systemd/linger。

`FAIL` 必须清零；`WARN` 逐条看（多数是"还没改 joy.yaml"这类正常前置）。

---

## 4. 步骤 B：打包与传输

在本机（源机）执行：

```bash
cd ~/robot_mqtt_ws/src/robot_bringup
tools/pack_workspace.sh /tmp HT-005
```

产物（约 80 KB）：

```text
/tmp/wondermeet_robot_HT-005_<时间戳>.tar.gz
  ├── robot_mqtt_ws/src/robot_bringup/
  ├── robot_mqtt_ws/src/robot_control_bridge/
  ├── robot_mqtt_ws/src/robot_mqtt_ws/
  ├── extras/joy.yaml                  # 已改造的两行话题名
  ├── extras/systemd/*.service         # 两个开机自启单元
  └── ...
/tmp/wondermeet_robot_HT-005_<时间戳>.MANIFEST.txt   # 来源/sha256/体积
```

传输并解包（`NAME` 换成实际文件名）：

```bash
scp /tmp/wondermeet_robot_HT-005_<时间戳>.tar.gz hightorque@<新机IP>:/tmp/

ssh hightorque@<新机IP>
# --strip-components=1 去掉包名那一层，直接落到 ~/robot_mqtt_ws 与 ~/extras
cd ~ && tar xzf /tmp/wondermeet_robot_HT-005_<时间戳>.tar.gz --strip-components=1
sha256sum /tmp/wondermeet_robot_HT-005_<时间戳>.tar.gz   # 与 MANIFEST.txt 里的一致即可
```

> 目标机已有 `~/robot_mqtt_ws` 时：先 `mv ~/robot_mqtt_ws ~/robot_mqtt_ws.bak.$(date +%s)`，
> 再解包，避免半新半旧。

---

## 5. 步骤 C：编译与自测

```bash
cd ~/robot_mqtt_ws
# 只有确实存在的目录才会匹配；未匹配的 glob 用 2>/dev/null 吞掉
chmod +x src/*/scripts/*.py src/*/tools/*.py src/*/tools/*.sh 2>/dev/null || true

source /opt/ros/noetic/setup.bash
catkin_make                       # 本工作区是 catkin_make 构建（.catkin_tools 已 CATKIN_IGNORE）
source devel/setup.bash
rospack profile                   # 刷新包索引，否则 roslaunch 可能找不到 launch 文件
```

单测（不联网、不动电机）：

```bash
cd ~/robot_mqtt_ws/src/robot_control_bridge
PYTHONPATH=scripts python3 -m unittest discover -s test -v
# 期望：Ran 44 tests … OK
```

> 本工作区是 `catkin_make` 构建，**不要**再 `catkin build`（会提示 previously built by catkin_make）。
> `scripts/*.py` 是纯 Python，`devel/lib/<pkg>/<name>.py` 里是 catkin 生成的 relay 脚本，
> 源码改了**必须重新 `catkin_make`** 才会生效。

---

## 6. 步骤 D：逐机配置

### 6.1 设备号 / IP / 型号

```bash
cd ~/robot_mqtt_ws/src
DEV=HT-005                 # ← 平台登记的设备号
IP=192.168.1.135           # ← 新机 IP

sed -i "s/^  device_number: .*/  device_number: \"${DEV}\"/" robot_mqtt_ws/config/hightorque.yaml
sed -i "s/^  source_ip: .*/  source_ip: \"${IP}\"/"          robot_mqtt_ws/config/hightorque.yaml
sed -i "s/^device_number: .*/device_number: \"${DEV}\"/"     robot_control_bridge/config/control_bridge.yaml

grep -n "device_number\|source_ip\|model" robot_mqtt_ws/config/hightorque.yaml \
                                           robot_control_bridge/config/control_bridge.yaml
```

> `src/robot_mqtt_ws/` 目录名是历史原因，包名是 `robot_mqtt_bridge`，别改目录名。

### 6.2 token（单独传递，600）

```bash
# 方式一：从本机直接 scp（推荐，避免粘贴到日志/历史）
scp ~/.config/wondermeet/bridge_token hightorque@<新机IP>:~/.config/wondermeet/bridge_token
ssh hightorque@<新机IP> 'chmod 600 ~/.config/wondermeet/bridge_token && wc -c ~/.config/wondermeet/bridge_token'
```

- 必须与平台给**这台机**签发的一致；换 token 后平台侧也要同步，否则表现为
  `bad signature` 计数持续上升、报文全丢。
- 权限收紧到 600（本机历史上是 644，预检会 `warn` 提示）。
- token 不进 git、不进日志、不进命令行历史。

### 6.3 systemd 单元

```bash
mkdir -p ~/.config/systemd/user ~/logs
cp ~/extras/systemd/robot-telemetry.service      ~/.config/systemd/user/
cp ~/extras/systemd/robot-control-bridge.service ~/.config/systemd/user/
systemctl --user daemon-reload

# 遥测：只读、可放心自愈
systemctl --user enable --now robot-telemetry.service
systemctl --user status robot-telemetry.service --no-pager | head -5

# 控制：首次部署建议先手工 dry_run 跑一遍（见第 8 节），确认后再 enable
# systemctl --user enable --now robot-control-bridge.service
```

开机自启还需要（只需一次）：`sudo loginctl enable-linger hightorque`。

> ⚠️ 本机还躺着一个 `robot-control.service`（旧项目 `workspace/robot_linux.aarch64`），
> 与本工作区无关，**不要 enable**，也别把 `systemctl --user status robot-control` 当成我们这套。

日志：`~/logs/robot-telemetry.log`、`~/logs/robot-control.log`。

---

## 7. 步骤 E：厂商侧唯一需要改的两行

`joy_teleop` 的输出要先进仲裁器，否则手柄和平台会抢 `/cmd_vel`：

```yaml
# ~/sim2real/src/sim2real_master/joy.yaml
walk:
  topic_name: /cmd_vel_teleop        # 原为 cmd_vel
mode_change:
  topic_name: /joy_msg_teleop        # 原为 /joy_msg
```

**必须两份都改**（launch 用的是 install 那份，只改 `src/` 重启后失效）：

```bash
cd ~/sim2real
cp -a install/share/sim2real_master/joy.yaml install/share/sim2real_master/joy.yaml.bak.$(date +%Y%m%d-%H%M%S)
cp -a src/sim2real_master/joy.yaml install/share/sim2real_master/joy.yaml
```

生效（`joy_teleop` 只在启动时读参数）：

```bash
source /opt/ros/noetic/setup.bash
rosparam load ~/sim2real/src/sim2real_master/joy.yaml
rosnode kill /joy_teleop && sleep 1
rosrun joy_teleop joy_teleop.py &
# 或直接重启底座那个终端里的 roslaunch sim2real_master pi_plus_rknn.launch
```

验证：

```bash
rostopic info /cmd_vel_teleop | head -3    # Publisher: /joy_teleop
rostopic info /joy_msg_teleop | head -3    # Publisher: /joy_teleop
rostopic info /cmd_vel        | head -3    # Publisher: 只有 /cmd_vel_mux（起来后）
```

---

## 8. 步骤 F：启动与验收

### 8.1 环境（每个新终端）

```bash
source /opt/ros/noetic/setup.bash
source ~/robot_mqtt_ws/devel/setup.bash
source ~/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/robot_mqtt_ws/src
```

> 顺序不能换：`sim2real/install/setup.bash` 会覆盖 `ROS_PACKAGE_PATH`，所以工作区 `src`
> 要在它**之后**追加；而 `robot_mqtt_ws/devel/setup.bash` 会重置 `PYTHONPATH`，
> 所以 `sim2real` 要在它**之后** source（否则 `sim2real_msg` 导入失败）。

### 8.2 启动

```bash
# 一次起齐「遥测 + 仲裁器 + 控制桥」，并自动等底座就绪
roslaunch robot_bringup robot_bringup.launch
```

首次部署想先只看报文不动电机：

```bash
roslaunch robot_bringup robot_bringup.launch dry_run:=true
```

用 systemd 的机器上等价于 `systemctl --user start robot-control-bridge.service`
（两者**只能选一个**，同时起会因节点重名互相踢）。

### 8.3 只读验收（不动电机）

```bash
# 1) 节点/话题/零速/状态一把梭
~/robot_mqtt_ws/src/robot_bringup/tools/bringup_check.sh 10

# 2) 桥状态（应有 action/joy 字段）
rostopic echo -n1 /control_bridge/status

# 3) 平台联调报文（只读，不发布）
cd ~/robot_mqtt_ws/src/robot_control_bridge
python3 tools/connectivity_check.py --device HT-005 --seconds 20
python3 tools/mqtt_monitor.py     --device HT-005 --duration 60

# 4) dance-1 全链路干跑（强制 dry_run，统计发布次数必须为 0）
python3 tools/dance_smoke.py --force-running
```

期望：`Ran 44 tests OK`；`bringup_check.sh` 全 `[ok]`；`/control_bridge/status` 里
`mqtt:true`、有 `action`/`joy` 字段；`dance_smoke` 末尾
`publish counts={'joy': 0, 'cmd': 0}` 且日志有 `END ... ok=True`。

### 8.4 平台侧验收

| # | 动作 | 期望 |
|---|---|---|
| 1 | 平台里该设备 `online` | 遥测 1 Hz 心跳（`wondermeet/robot/<DEV>/state`） |
| 2 | 开始接管 → `GET …/control` | `enabled`/`channel_connected`/`online` 均 true，`actions` 含 `dance-1` |
| 3 | 点「站立」「解锁」 | 状态从 `init`→`standby`→`running` |
| 4 | 按住方向键 | 机器人动，松手 800 ms 内停 |
| 5 | 点「跳舞1」 | 只执行一次，动作结束后回零；日志 `action dance-1 START/END` |
| 6 | 手柄 `LT+RT+十字键上` | 同样只触发一次；动作中再按不重复 |
| 7 | 动作中点「停止」 | 立即停车（`aborted_by_stop`） |

> dance-1 需要机器人处于 `running`，否则桥会拒绝并记录
> `action dance-1 rejected, robot state='init' (need running)` —— 这是**安全设计**，不是故障。

### 8.5 dance-1（跳舞1）要点

| 项 | 值 |
|---|---|
| 平台指令 | `{"action":"action","action_id":"dance-1"}`，TTL 10 s |
| 手柄组合键 | `LT + RT + 十字键上`（沿触发，80 ms 去抖，最小间隔 1.5 s） |
| 桥订阅 | `/joy_msg_teleop`（`joy.source=joy_msg`，即 teleop 已映射后的 Joy） |
| 注入帧 | `/joy_msg_web` = `{lt:-1, rt:-1, dpad_vertical:+1}`，其余 0 |
| 厂商落点 | `byd_bb`（"fantastic baby"，附带音频 `~/audio/BB_kangrao.wav`） |
| 参数 | `actions/dance_1/duration_s=30`、`max_s=45`、`zero_hold_s=0.25` |
| 前置状态 | 仅 `running`；`init/standby/lock/crouch` 一律拒绝并记录 |

设计要点（详见 `robot_control_bridge/docs/dance1.md`）：

- **唯一触发源**：控制桥心跳新鲜（2 s）时，mux 丢弃 teleop 里同款 `lt+rt+dpu` 帧，
  只让桥注入的那一帧到达厂商 —— 否则厂商原生触发 + 桥注入会跳两次。
  桥挂掉后自动 fail-open 回厂商原生行为（可用 `rosparam set /cmd_vel_mux/suppress_action_combo false` 强制关闭）。
- **单次执行**：`action_lock` 非阻塞抢锁，动作中的新触发只记日志丢弃；`stop` 会让动作线程
  立即停止等待并回零。
- ⚠️ **v1 已知限制：dance-1 不可安全中止**。平台 `stop` 只是让桥停止等待/回零，
  厂商策略会跳完（~30 s 量级）；需要立刻静止只能物理急停/断电。实机验收务必留足空间、
  有人看护。

---

## 9. 故障排查（按本机真实踩坑整理）

| 症状 | 根因 | 处理 |
|---|---|---|
| `/cmd_vel_mux` 狂刷 `AttributeError: module 'control_protocol' has no attribute 'is_dance_combo'` | roslaunch 跑的是 catkin relay，`exec` 到独立 dict，`import` 到的是空壳；节点 `sys.path[0]` 是 relay 目录 | 每个 `scripts/*.py` 顶部必须有 `sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))`；改完要重新 `catkin_make` |
| 前端/平台显示离线，但控制桥明明在跑 | 遥测桥没起（平台"在线"只看 `.../state`） | `rosnode list \| grep fsm_mqtt_bridge`；起 `robot-telemetry.service` 或 `robot_bringup.launch` |
| `roslaunch` 报 `is neither a launch file in package` | `ROS_PACKAGE_PATH` 被 `sim2real/install/setup.bash` 覆盖 | 在它之后追加 `~/robot_mqtt_ws/src`，并 `rospack profile` |
| `Cannot load message class for [sim2real_msg/StateInfo]` | `PYTHONPATH` 被 devel 覆盖 | 先 source devel，再 source `~/sim2real/install/setup.bash` |
| 重启后手柄又直连 `/cmd_vel` | 只改了 `src/` 的 `joy.yaml` | 同步 `install/share/sim2real_master/joy.yaml`（第 7 节） |
| 两台机轮流掉线 | `device_number` 相同 → MQTT client_id 冲突 | 改 `device_number`，两台机必须不同 |
| `bad signature` 持续增长 | token 与平台不一致 / 权限被人读过 | 重新下发 token，`chmod 600`，确认平台侧同步 |
| `UserWarning: '~actions/dance-1/…' is not a legal ROS graph resource name` | ROS 参数名不允许 `-` | 参数键用 `dance_1`，动作 ID 字符串仍是 `dance-1` |
| 平台按方向键机器人几乎不动 | 速度落在步态死区 | `forward/backward 0.35`、`strafe 0.45`、`turn 1.20`（见 `deployment.md` §4.2） |
| `move ignored … need running` | 没解锁 | 先「解锁」到 `running` |
| `robot-control-bridge.service` 显示 `failed`、但遥测正常、网页点了没反应 | 开机时两个 unit 同时 `roslaunch`，都没看到 master 就各自抢 11311，控制侧 `ERROR: Unable to start XML-RPC server, port 11311 is already in use` 后 exit 1 | 控制側已经 `roslaunch --wait` + `ExecStartPre` 等 master（≤180s）。老单元需按 `systemd/robot-control-bridge.service` 更新并 `daemon-reload` |
| 平台显示在线、点「解锁/前进」完全没反应，日志 `state=None` | `/sim2real_state_info` 只在状态切换时发一次、无 latch，桥晚于切换启动就永远收不到 | 已默认用 `/fsm_state` 兜底（`state.fsm_fallback: true`）；确认 `/fsm_state` 在发布，`/control_bridge/status` 里 `state_source` 应为 `fsm`；细节见 `robot_control_bridge/docs/dance1.md` §8 |
| 点「站立」机器人不动，日志 `pulse lock … ended in 'running'` | 蹲着的机器人被 `/fsm_state` 兜底判成 `running`，旧代码在 `running` 下发的是 `lock`(`lt+rt+lb`)——`lb` 只是站立姿态下的 `running↔standby` 开关，不是起身键 | 已改为：状态不可信或非站立时一律发 `start`(`lt+rt+start`)；`lb` 只用于「锁定/解锁」。细节与实测数据见 `robot_control_bridge/docs/dance1.md` §9 |
| 桥起来后 `/cmd_vel` 有两个 publisher | 旧 `joy_teleop` 还直连 | mux 会打印 `single-writer violation` 并暂停接管，改完 `joy.yaml` 重启 `joy_teleop` |

---

## 10. 回滚（1 分钟）

```bash
# 1) 先停 systemd 托管的组件（否则 rosnode kill 后会被自动拉起）
systemctl --user disable --now robot-control-bridge.service robot-telemetry.service 2>/dev/null

# 2) 停手工起的组件（不碰底座）
~/robot_mqtt_ws/src/robot_bringup/tools/stop_all.sh

# 3) 还原 joy.yaml（两份）
cd ~/sim2real
cp -a src/sim2real_master/joy.yaml.bak.<时间戳>        src/sim2real_master/joy.yaml
cp -a install/share/sim2real_master/joy.yaml.bak.<时间戳> install/share/sim2real_master/joy.yaml
rosparam load src/sim2real_master/joy.yaml
rosnode kill /joy_teleop && sleep 1 && rosrun joy_teleop joy_teleop.py &
```

还原后手柄直连 `/cmd_vel`、`/joy_msg`，行为与移植前完全一致；遥测不受影响（平台仍在线，只是控制会失败）。

---

## 11. 附录 A：移植完成检查单

- [ ] `port_preflight.sh` 无 `FAIL`
- [ ] 工作区解包位置正确、旧版本已备份
- [ ] `catkin_make` 成功、`rospack profile` 已跑
- [ ] 单测 `Ran 44 tests OK`
- [ ] 两个 YAML 的 `device_number` 已改且与平台一致、两台机不同
- [ ] `source_ip` 已改
- [ ] token 600 / ≥32 字符 / 与平台一致
- [ ] `joy.yaml` 两份都已改，`/cmd_vel_teleop`、`/joy_msg_teleop` 有 `/joy_teleop` 发布者
- [ ] `bringup_check.sh` 全 `[ok]`
- [ ] `dance_smoke.py --force-running` 发布次数 0、`END ok=True`
- [ ] 平台显示 online、可接管、`actions` 含 `dance-1`
- [ ] 实机：方向键 / 站立 / 解锁 / 跳舞1 / 手柄组合键 / 停止 各验一次
- [ ] 拔网线、杀进程各验一次：800 ms 内停住，重启后静止
- [ ] `robot-telemetry.service` 已 enable，重启机器后平台仍 online

---

## 12. 附录 B：命令速查

```bash
# 环境
source /opt/ros/noetic/setup.bash
source ~/robot_mqtt_ws/devel/setup.bash
source ~/sim2real/install/setup.bash
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/robot_mqtt_ws/src

# 打包/预检（源机 / 目标机）
tools/pack_workspace.sh /tmp HT-005
tools/port_preflight.sh HT-005

# 构建/测试
cd ~/robot_mqtt_ws && catkin_make && rospack profile
cd ~/robot_mqtt_ws/src/robot_control_bridge && PYTHONPATH=scripts python3 -m unittest discover -s test -v

# 启动/停止
roslaunch robot_bringup robot_bringup.launch
systemctl --user start|stop|status robot-telemetry.service
~/robot_mqtt_ws/src/robot_bringup/tools/stop_all.sh

# 观察
rostopic echo -n1 /control_bridge/status
rostopic echo -n1 /sim2real_state_info
rostopic hz /fsm_state            # 兜底状态源，必须持续有
python3 ~/robot_mqtt_ws/src/robot_control_bridge/tools/mqtt_monitor.py --device HT-005 --duration 30
tail -f ~/logs/robot-telemetry.log
```