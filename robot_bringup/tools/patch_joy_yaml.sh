#!/usr/bin/env bash
# 把厂商 joy.yaml 的两个话题名改成 mux 的输入名（Mini Pi 只有一份 joy.yaml）。
#
# 为什么要改：cmd_vel_mux 必须是 /cmd_vel、/joy_msg 的唯一写入者，
# 而厂商 joy_teleop 的输出话题名写死在 joy.yaml 的 topic_name 里；
# 不能对 include 做 remap（那会把 sim2real_master_node 的订阅一起改掉）。
#
# 改什么：
#   teleop.walk.topic_name        cmd_vel   -> /cmd_vel_teleop
#   teleop.mode_change.topic_name /joy_msg  -> /joy_msg_teleop
#
# 用法:
#   tools/patch_joy_yaml.sh                 # 自动找已存在的 joy.yaml 并改造
#   tools/patch_joy_yaml.sh --check         # 只检查，不改
#   tools/patch_joy_yaml.sh --revert        # 用最近一次备份还原
#   tools/patch_joy_yaml.sh /path/joy.yaml  # 指定文件
#
# 改完必须重启底座（joy_teleop 只在启动时读一次参数），否则 mux 收不到手柄。
set -eu

CHECK=0
REVERT=0
TARGET=""
for arg in "$@"; do
    case "${arg}" in
        --check)  CHECK=1 ;;
        --revert) REVERT=1 ;;
        -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
        -*) echo "unknown option: ${arg}" >&2; exit 2 ;;
        *) TARGET="${arg}" ;;
    esac
done

CANDIDATES=(
    /home/hightorque/install/share/sim2real_master/joy.yaml
    /home/hightorque/sim2real/install/share/sim2real_master/joy.yaml
    /home/hightorque/sim2real/src/sim2real_master/joy.yaml
    /home/hightorque/hightorque_rl_control_box-sw-pizk-r-pkg-2.0.0/src/sim2real_master/joy.yaml
)

if [ -n "${TARGET}" ]; then
    FILES=("${TARGET}")
else
    FILES=()
    for f in "${CANDIDATES[@]}"; do
        [ -f "${f}" ] && FILES+=("${f}")
    done
fi

if [ "${#FILES[@]}" -eq 0 ]; then
    echo "[FAIL] 没找到 joy.yaml；用 $0 /path/to/joy.yaml 指定" >&2
    exit 1
fi

patched_ok() { grep -q "topic_name: */cmd_vel_teleop" "$1" && grep -q "topic_name: */joy_msg_teleop" "$1"; }

for f in "${FILES[@]}"; do
    echo "---- ${f}"
    if [ "${REVERT}" -eq 1 ]; then
        bak=$(ls -1t "${f}".bak.* 2>/dev/null | head -1 || true)
        if [ -z "${bak}" ]; then
            echo "[FAIL] 没有备份可还原" >&2
            exit 1
        fi
        cp -a "${bak}" "${f}"
        echo "[ok]   已还原自 ${bak}"
        continue
    fi

    if patched_ok "${f}"; then
        echo "[ok]   已经是 /cmd_vel_teleop + /joy_msg_teleop，无需改动"
        continue
    fi
    if [ "${CHECK}" -eq 1 ]; then
        echo "[FAIL] 未改造（walk.topic_name 应为 /cmd_vel_teleop，mode_change.topic_name 应为 /joy_msg_teleop）"
        continue
    fi

    bak="${f}.bak.$(date +%Y%m%d-%H%M%S)"
    cp -a "${f}" "${bak}"
    # 只替换 topic_name 行，其余保持原样（缩进/注释/顺序都不动）
    sed -i \
        -e 's|^\([[:space:]]*topic_name:[[:space:]]*\)cmd_vel[[:space:]]*$|\1/cmd_vel_teleop|' \
        -e 's|^\([[:space:]]*topic_name:[[:space:]]*\)/joy_msg[[:space:]]*$|\1/joy_msg_teleop|' \
        "${f}"
    if patched_ok "${f}"; then
        echo "[ok]   已改造（备份 ${bak}）"
    else
        echo "[FAIL] 改造后校验失败，已回滚" >&2
        cp -a "${bak}" "${f}"
        exit 1
    fi
done

echo
echo "改完请重启底座让 joy_teleop 重新加载参数："
echo "  # 关掉 sim2real_install_pi.sh 的终端，再双击桌面图标 / 重跑脚本"
echo "  source ~/install/setup.bash && roslaunch sim2real_master joy_control_pi.launch"
echo "然后确认： rostopic info /cmd_vel_teleop | grep joy_teleop"
