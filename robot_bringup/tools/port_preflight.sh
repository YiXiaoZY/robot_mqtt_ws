#!/usr/bin/env bash
# 新机预检（只读，不碰任何运动话题）：把 robot_mqtt_ws 移植到另一台机器人之前，
# 逐项确认目标机是否具备运行条件。全部通过再去拷贝/编译。
#
# 用法: tools/port_preflight.sh [设备号]
#   例: tools/port_preflight.sh HT-005
# 退出码: 0=全部通过(允许有 warn)；1=存在 FAIL 项
set -u

DEVICE="${1:-}"

# 注意：先 source 再开 set -u，否则 ROS 的 setup.bash 会因 ROS_DISTRO 未定义退出
set +u
source /opt/ros/noetic/setup.bash 2>/dev/null || true
source /home/hightorque/sim2real/install/setup.bash 2>/dev/null || true
set -u
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://127.0.0.1:11311}

FAIL=0
WARN=0
ok()   { echo "[ok]   $*"; }
bad()  { echo "[FAIL] $*"; FAIL=$((FAIL+1)); }
warn() { echo "[warn] $*"; WARN=$((WARN+1)); }

echo "== 目标机: $(hostname)  $(lsb_release -ds 2>/dev/null || echo '(无 lsb_release)') =="
[ -n "${DEVICE}" ] && echo "== 计划设备号: ${DEVICE} ==" || warn "未传设备号，跳过一致性提示（建议: $0 HT-005）"

echo "---- 1. 操作系统 / ROS / Python ----"
python3 -V 2>/dev/null | grep -q "3\.8" && ok "python3 $(python3 -V 2>&1 | awk '{print $2}')" \
    || warn "Python 不是 3.8（本机实测 3.8.10，其它版本未验证）"
[ -n "${ROS_DISTRO:-}" ] && ok "ROS_DISTRO=${ROS_DISTRO}" || bad "ROS 未安装或未 source /opt/ros/noetic/setup.bash"
python3 -c "import paho.mqtt.client as m; print(getattr(m,'__version__','?'))" >/dev/null 2>&1 \
    && ok "paho-mqtt 可用（本机 1.6.1）" \
    || bad "缺少 paho-mqtt：sudo apt-get install -y python3-paho-mqtt"

echo "---- 2. 厂商底座（sim2real） ----"
SIM=$(rospack find sim2real_master 2>/dev/null || true)
[ -n "${SIM}" ] && ok "sim2real_master: ${SIM}" || bad "找不到 sim2real_master（底座未安装/未 source install/setup.bash）"
if python3 -c "from sim2real_msg.msg import Joy, StateInfo" >/dev/null 2>&1; then
    ok "sim2real_msg 可导入（PYTHONPATH 含 sim2real/install）"
else
    bad "sim2real_msg 无法导入：检查 /home/hightorque/sim2real/install/lib/python3/dist-packages 是否在 PYTHONPATH"
fi
[ -x /home/hightorque/sim2real/install/lib/sim2real_master/sim2real_master_node ] \
    && ok "sim2real_master_node 二进制存在" || bad "缺 sim2real_master_node"
[ -x /home/hightorque/sim2real/install/lib/livelybot_bringup/robot_emergency_stop ] \
    && ok "robot_emergency_stop 二进制存在（LT+RT+Xbox 硬断电）" \
    || warn "缺 robot_emergency_stop：dance-1 组合键与它不冲突，但现场急停链不完整"

echo "---- 3. joy.yaml 两步改造是否已落下（src 与 install 两份都要改） ----"
for f in /home/hightorque/sim2real/src/sim2real_master/joy.yaml \
         /home/hightorque/sim2real/install/share/sim2real_master/joy.yaml; do
    if [ -f "$f" ]; then
        if grep -q "/cmd_vel_teleop" "$f" && grep -q "/joy_msg_teleop" "$f"; then
            ok "joy.yaml 已改造: $f"
        else
            bad "joy.yaml 未改造（应输出到 /cmd_vel_teleop、/joy_msg_teleop）: $f"
        fi
    else
        bad "joy.yaml 不存在: $f"
    fi
done

echo "---- 4. 动作库 / 音频（dance-1 = 厂商 byd_bb） ----"
[ -f /home/hightorque/action_library/policy/byd_bb/param.yaml ] \
    && ok "action_library/policy/byd_bb 存在" || bad "缺 action_library/policy/byd_bb（dance-1 依赖）"
[ -f /home/hightorque/audio/BB_kangrao.wav ] \
    && ok "音频 BB_kangrao.wav 存在" || warn "缺 audio/BB_kangrao.wav：动作能跑但没声音"
RCFG_DIR=/home/hightorque/sim2real/src/sim2real/robot_config
RTYPE=$(rosparam get /sim2real_master_node/robot_type 2>/dev/null || true)
RCFG="${RCFG_DIR}/pi_plus-${RTYPE}/custom_action.yaml"
if [ -n "${RTYPE}" ] && [ -f "${RCFG}" ]; then
    if python3 - "${RCFG}" <<'PY'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
for item in (cfg[0] if isinstance(cfg, list) else cfg).get("policy_change_config") or []:
    if item.get("name") == "byd_bb":
        sys.exit(0 if str(item.get("key", "")).strip() == "lt+rt+dpu" else 2)
sys.exit(3)
PY
    then
        ok "custom_action.yaml(机器人 ${RTYPE}): byd_bb <- lt+rt+dpu"
    else
        warn "custom_action.yaml(机器人 ${RTYPE}) 里 byd_bb 不是 lt+rt+dpu，需按机型核对键位: ${RCFG}"
    fi
else
    warn "未找到 pi_plus-${RTYPE}/custom_action.yaml（rosparam robot_type 取不到？按机型手工核对 byd_bb 键位）"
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
        && ok "NTP 已同步" || warn "NTP 未同步：action/move 的 TTL 校验会误判过期"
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
    echo "== 有 FAIL 项，先补齐再移植 =="
    exit 1
fi
echo "== 预检通过，可以开始拷贝工作区 =="