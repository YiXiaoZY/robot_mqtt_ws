#!/usr/bin/env bash
# 等在跑的底座就绪，再启动目标节点。
# 用法（给 roslaunch 的 launch-prefix）：
#   launch-prefix="$(find robot_bringup)/scripts/wait_for_base.sh 60 0"
#
# 判定"底座就绪"的两个条件（任一不满足就每秒重试）：
#   1) /sim2real_master_node 在 rosnode list 里
#   2) /cmd_vel_teleop 已有 /joy_teleop 这个 publisher
# 超时后不阻塞启动，只打印告警（避免底座异常时控制链路永远起不来）。

set -u
max_wait="${1:-60}"
shift || true
post_delay="${1:-0}"
shift || true

max_wait_int="${max_wait%.*}"
start=$(date +%s)

while true; do
    if rosnode list 2>/dev/null | grep -qx "/sim2real_master_node" \
       && rostopic info /cmd_vel_teleop 2>/dev/null | grep -q "/joy_teleop"; then
        echo "[wait_for_base] base ready after $(( $(date +%s) - start ))s"
        break
    fi
    if [ $(( $(date +%s) - start )) -ge "${max_wait_int}" ]; then
        echo "[wait_for_base] WARN: timeout ${max_wait}s, base not ready, starting anyway: $*"
        break
    fi
    sleep 1
done

if [ "${post_delay}" != "0" ] && [ "${post_delay}" != "0.0" ]; then
    echo "[wait_for_base] post delay ${post_delay}s"
    sleep "${post_delay}"
fi

exec "$@"
