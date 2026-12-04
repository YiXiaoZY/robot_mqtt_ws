# robot_bringup（Mini Pi）

总启动包：把原厂 `sim2real_master` 底座、遥测桥、控制桥按正确顺序拉起来，并提供移植/部署工具。

## 文件

| 路径 | 作用 |
| --- | --- |
| `launch/base.launch` | 起原厂底座；`robot_launch` 默认 `joy_control_pi.launch`（Mini Pi） |
| `launch/telemetry.launch` | 起 `robot_mqtt_bridge`（MQTT 遥测） |
| `launch/control.launch` | 起 `cmd_vel_mux` + `control_bridge`，带 `wait_for_base.sh` 等待 |
| `launch/robot_bringup.launch` | 总入口，`base/telemetry/control/dry_run/output_enabled` 四个开关 |
| `scripts/wait_for_base.sh` | `launch-prefix`：等 `/sim2real_master_node` 与 `/cmd_vel_teleop` 就绪 |
| `systemd/robot-*.service` | 开机自启（headless 用），路径按 Mini Pi 写死 |
| `tools/port_preflight.sh` | 部署前只读预检 |
| `tools/patch_joy_yaml.sh` | 改造厂商 joy.yaml 的两个话题名 |
| `tools/pack_workspace.sh` | 打移植包（源码 + 改造过的 joy.yaml + systemd 单元） |
| `tools/bringup_check.sh` | 启动后自检（节点/话题/四个电池量/零速） |
| `tools/stop_all.sh` | 停本工作区节点，不动底座 |

## 用法

```bash
# 日常（底座已由桌面自启拉起）
roslaunch robot_bringup robot_bringup.launch base:=false

# 干跑（不动车）
roslaunch robot_bringup control.launch dry_run:=true output_enabled:=false

# 只起遥测
roslaunch robot_bringup telemetry.launch

# 只起控制
roslaunch robot_bringup control.launch
```

## 新机器上线三步

```bash
tools/port_preflight.sh <设备号>       # 1) 预检
tools/patch_joy_yaml.sh                # 2) 改 joy.yaml 并重启底座
tools/bringup_check.sh                 # 3) 起来后自检
```

打包搬机器：

```bash
tools/pack_workspace.sh /tmp <设备号>
```

详细步骤见 `docs/porting.md`，控制桥/遥测的实现见各自包的 `docs/`。
