#!/usr/bin/env bash
# Mini Pi 部署预检（只读，不碰任何运动话题）：确认目标机具备运行条件。
# 全部通过再去编译/接管。
#
# 用法: tools/port_preflight.sh [设备号]
#   例: tools/port_preflight.sh HT-001
# 退出码: 0=全部通过(允许有 warn)；1=存在 FAIL 项
set -u

DEVICE="${1:-}"

# 注意：先 source 再开 set -u，否则 ROS 的 setup.bash 会因 ROS_DISTRO 未定义退出
set +u
source /opt/ros/noetic/setup.bash 2>/dev/null || true
source /home/hightorque/install/setup.bash 2>/dev/null || true
set -u
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://127.0.0.1:11311}

FAIL=0
WARN=0
ok()   { echo "[ok]   $*"; }
bad()  { echo "[FAIL] $*"; FAIL=$((FAIL+1)); }
warn() { echo "[warn] $*"; WARN=$((WARN+1)); }

echo "== 目标机: $(hostname)  $(lsb_release -ds 2>/dev/null || echo '(无 lsb_release)') =="
[ -n "${DEVICE}" ] && echo "== 计划设备号: ${DEVICE} ==" || warn "未传设备号，跳过一致性提示（建议: $0 HT-001）"

echo "---- 1. 操作系统 / ROS / Python ----"
python3 -V 2>/dev/null | grep -q "3\.8" && ok "python3 $(python3 -V 2>&1 | awk '{print $2}')" \
    || warn "Python 不是 3.8（本机实测 3.8.10，其它版本未验证）"
[ -n "${ROS_DISTRO:-}" ] && ok "ROS_DISTRO=${ROS_DISTRO}" || bad "ROS 未安装或未 source /opt/ros/noetic/setup.bash"
python3 -c "import paho.mqtt.client as m; print(getattr(m,'__version__','?'))" >/dev/null 2>&1 \
    && ok "paho-mqtt 可用（本机 1.6.1）" \
    || bad "缺少 paho-mqtt：sudo apt-get install -y python3-paho-mqtt"

echo "---- 2. 厂商底座（sim2real） ----"
SIM=$(rospack find sim2real_master 2>/dev/null || true)
[ -n "${SIM}" ] && ok "sim2real_master: ${SIM}" || bad "找不到 sim2real_master（底座未安装/未 source ~/install/setup.bash）"
# 控制桥只 import sim2real_msg/Joy；不需要 StateInfo（Mini Pi 没有 state_info 话题）
if python3 -c "from sim2real_msg.msg import Joy" >/dev/null 2>&1; then
    ok "sim2real_msg 可导入（Joy）"
else
    bad "sim2real_msg 无法导入：检查 /home/hightorque/install/lib/python3/dist-packages 是否在 PYTHONPATH"
fi
[ -x /home/hightorque/install/lib/sim2real_master/sim2real_master_node ] \
    && ok "sim2real_master_node 二进制存在" || bad "缺 sim2real_master_node"
[ -f "${SIM:-/nonexistent}/launch/joy_control_pi.launch" ] \
    && ok "joy_control_pi.launch 存在（Mini Pi 机型）" \
    || warn "缺 joy_control_pi.launch：机型可能不是 Mini Pi，核对 launch 名"

echo "---- 3. joy.yaml 是否已改造（Mini Pi 只有 install 一份） ----"
JOY=/home/hightorque/install/share/sim2real_master/joy.yaml
if [ -f "${JOY}" ]; then
    if grep -q "/cmd_vel_teleop" "${JOY}" && grep -q "/joy_msg_teleop" "${JOY}"; then
        ok "joy.yaml 已改造: ${JOY}"
    else
        bad "joy.yaml 未改造（walk.topic_name 应为 /cmd_vel_teleop，mode_change.topic_name 应为 /joy_msg_teleop）: ${JOY}"
        echo "       修复: tools/patch_joy_yaml.sh 然后重启底座"
    fi
else
    bad "joy.yaml 不存在: ${JOY}"
fi

echo "---- 4. 底座是否在跑 / 话题是否齐全（Mini Pi 没有 /sim2real_state_info） ----"
if rosnode list 2>/dev/null | grep -qx "/sim2real_master_node"; then
    ok "/sim2real_master_node 在线"
else
    warn "底座未运行：先确认桌面自启（sim2real_install_pi.sh）已拉起 joy_control_pi.launch"
fi
for topic in /fsm_state /battery_level /battery_voltage /battery_current /battery_temperature \
             /cmd_vel_teleop /joy_msg_teleop; do
    if rostopic list 2>/dev/null | grep -qx "${topic}"; then
        ok "话题 ${topic}"
    else
        warn "话题 ${topic} 当前不存在（底座没起来时属正常）"
    fi
done
if rostopic list 2>/dev/null | grep -qx "/sim2real_state_info"; then
    warn "存在 /sim2real_state_info：本分支不订阅它，无影响"
fi

echo "---- 5. token（与平台共享，600 权限，≥32 字符） ----"
TOKEN=~/.config/wondermeet/bridge_token
if [ -f "${TOKEN}" ]; then
    MODE=$(stat -c %a "${TOKEN}")
    LEN=$(wc -c < "${TOKEN}" | tr -d ' ')
    [ "${MODE}" = "600" ] && ok "token 权限 600" || warn "token 权限是 ${MODE}，建议: chmod 600 ${TOKEN}"
    [ "${LEN}" -ge 32 ] && ok "token 长度 ${LEN}" || bad "token 太短（${LEN}），控制桥会拒绝启动"
else
    bad "缺 token: ${TOKEN}（向平台要该机器人型号的 HMAC token，勿用其它机器人的）"
fi

echo "---- 6. 网络 / Broker / 时间 ----"
python3 - <<'PY'
import socket, sys
try:
    s = socket.create_connection(("192.168.1.128", 1883), timeout=3)
    s.close()
    print("[ok]   Broker 192.168.1.128:1883 可连")
except Exception as exc:
    print("[FAIL] Broker 192.168.1.128:1883 不可达: %s" % exc)
    sys.exit(1)
PY
[ $? -ne 0 ] && FAIL=$((FAIL+1))
if command -v timedatectl >/dev/null 2>&1; then
    timedatectl show -p NTPSynchronized --value 2>/dev/null | grep -q yes \
        && ok "NTP 已同步" || warn "NTP 未同步：move/state 的 TTL 校验会误判过期"
fi

echo '---- 7. 目标机既有状态（决定走覆盖还是新增） ----'
[ -d /home/hightorque/robot_mqtt_ws ] \
    && warn "目标机已存在 /home/hightorque/robot_mqtt_ws（先备份或确认要覆盖）" \
    || ok "目标机无 robot_mqtt_ws（干净安装）"
systemctl --user is-system-running >/dev/null 2>&1 \
    && ok "systemd --user 可用（可做开机自启）" || warn "systemd --user 不可用：只能手工 roslaunch"
loginctl show-user "$(id -un)" 2>/dev/null | grep -q "Linger=yes" \
    && ok "linger 已开（用户服务开机即起）" || warn "linger 未开：sudo loginctl enable-linger $(id -un)"

echo
echo "== 汇总: FAIL=${FAIL} WARN=${WARN} =="
if [ "${FAIL}" -gt 0 ]; then
    echo "== 有 FAIL 项，先补齐再部署 =="
    exit 1
fi
echo "== 预检通过，可以开始编译/接管 =="
