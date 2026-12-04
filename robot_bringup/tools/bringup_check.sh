#!/usr/bin/env bash
# 启动后自检：等节点就绪，然后逐项检查关键话题与状态。
# 用法: tools/bringup_check.sh [等待秒数，默认 22]
set -u
wait_s="${1:-22}"

# 注意：必须先 source 再开 set -u，否则 ROS 的 setup.bash 会因
# ROS_DISTRO 未定义而提前退出（unbound variable）。
set +u
source /opt/ros/noetic/setup.bash 2>/dev/null || true
source /home/hightorque/robot_mqtt_ws/devel/setup.bash 2>/dev/null || true
source /home/hightorque/install/setup.bash 2>/dev/null || true
set -u
export ROS_PACKAGE_PATH=${ROS_PACKAGE_PATH:-}:/home/hightorque/robot_mqtt_ws/src
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://127.0.0.1:11311}

echo "== 等待 ${wait_s}s（让延迟启动的 mux/bridge 就绪） =="
sleep "${wait_s}"

fail=0
check_node() {
    if rosnode list 2>/dev/null | grep -qx "/$1"; then
        echo "[ok] 节点 /$1"
    else
        echo "[FAIL] 节点 /$1 不在"
        fail=1
    fi
}

check_topic_pub() {  # topic expected_pub
    local info
    info=$(timeout 6 rostopic info "$1" 2>/dev/null)
    if echo "${info}" | grep -q "$2"; then
        echo "[ok] $1 publisher 含 $2"
    else
        echo "[FAIL] $1 期望 publisher=$2"
        echo "${info}" | sed -n '/Publishers/,$p' | head -5
        fail=1
    fi
}

check_topic_alive() {  # topic：只要有 publisher 就算过（电池等只读话题）
    local info
    info=$(timeout 6 rostopic info "$1" 2>/dev/null)
    if echo "${info}" | grep -q "Publishers"; then
        echo "[ok] $1 有 publisher"
    else
        echo "[FAIL] $1 没有 publisher"
        fail=1
    fi
}

echo "---- 节点 ----"
check_node sim2real_master_node
check_node fsm_mqtt_bridge
check_node cmd_vel_mux
check_node control_bridge

echo "---- 话题 ----"
check_topic_pub /cmd_vel /cmd_vel_mux
check_topic_pub /joy_msg /cmd_vel_mux
check_topic_pub /cmd_vel_teleop /joy_teleop
check_topic_pub /joy_msg_teleop /joy_teleop

echo "---- 四个状态量（遥测源） ----"
for topic in /battery_level /battery_voltage /battery_current /battery_temperature; do
    check_topic_alive "${topic}"
done

echo "---- 运动输出（应为零速，linear.z=1.0） ----"
timeout 6 rostopic echo -n1 /cmd_vel 2>/dev/null | head -8

echo "---- 控制桥状态 ----"
timeout 6 rostopic echo -n1 /control_bridge/status 2>/dev/null

echo "---- 运行状态（Mini Pi 只有 /fsm_state） ----"
timeout 4 rostopic echo -n1 /fsm_state 2>/dev/null

if [ "${fail}" -eq 0 ]; then
    echo "== 自检通过 =="
else
    echo "== 自检有失败项，见上方 [FAIL] =="
fi
exit "${fail}"
