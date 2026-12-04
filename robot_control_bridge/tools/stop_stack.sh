#!/usr/bin/env bash
# 停止 WonderMeet 控制栈（只停新增的三个节点，不动步态底座）
# 用法: ./tools/stop_stack.sh
set -u
source /opt/ros/noetic/setup.bash 2>/dev/null || true
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://127.0.0.1:11311}

echo "[1/3] 先停控制桥（不再产生新的运动意图）"
rosnode kill /control_bridge 2>/dev/null || true
sleep 1

echo "[2/3] 停仲裁器（它会在退出前把 /cmd_vel 归零）"
rosnode kill /cmd_vel_mux 2>/dev/null || true
sleep 1

echo "[3/3] 停遥测桥"
rosnode kill /fsm_mqtt_bridge 2>/dev/null || true
sleep 1

# 兜底：杀掉残留的 roslaunch 父进程（不会匹配到本脚本自身）
pkill -f "roslaunch robot_control_bridge" 2>/dev/null || true
pkill -f "roslaunch robot_mqtt_bridge" 2>/dev/null || true

echo "--- 剩余相关节点 ---"
rosnode list 2>/dev/null | grep -E "control_bridge|cmd_vel_mux|fsm_mqtt" || echo "已全部停止"
echo "步态底座（sim2real_master）未改动，仍可手柄操作。"