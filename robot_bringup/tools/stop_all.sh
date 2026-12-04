#!/usr/bin/env bash
# 只停控制三件套（控制桥 → 仲裁器 → 遥测桥），不动步态底座，手柄始终可用。
# 用法: tools/stop_all.sh
set -u
set +u   # 先 source 再开 -u，避免 ROS setup.bash 里 ROS_DISTRO 未定义导致退出
source /opt/ros/noetic/setup.bash 2>/dev/null || true
set -u
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://127.0.0.1:11311}

echo "[1/3] 停控制桥（不再产生新的运动意图）"
rosnode kill /control_bridge 2>/dev/null || true
sleep 1

echo "[2/3] 停仲裁器（退出前会把 /cmd_vel 归零）"
rosnode kill /cmd_vel_mux 2>/dev/null || true
sleep 1

echo "[3/3] 停遥测桥"
rosnode kill /fsm_mqtt_bridge 2>/dev/null || true
sleep 1

# 兜底：清掉可能残留的 roslaunch 父进程（模式不会匹配本脚本自身）
pkill -f "roslaunch robot_control_bridge" 2>/dev/null || true
pkill -f "roslaunch robot_mqtt_bridge" 2>/dev/null || true

echo "---- 剩余相关节点 ----"
rosnode list 2>/dev/null | grep -E "control_bridge|cmd_vel_mux|fsm_mqtt" || echo "已全部停止"
echo "步态底座（sim2real_master）未改动。"
echo "若用 roslaunch robot_bringup 起的，记得在那个终端 Ctrl-C。"