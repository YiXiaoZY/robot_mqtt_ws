#!/usr/bin/env bash
# 打包移植包：把本机 robot_mqtt_ws 的源码 + 需要一起带走的 extras 打成一个 tar.gz。
#
# 用法: tools/pack_workspace.sh [输出目录] [设备号]
#   例: tools/pack_workspace.sh /tmp HT-005
#
# 产物:
#   <输出目录>/wondermeet_robot_<设备号>_<时间戳>.tar.gz
#   ├── robot_mqtt_ws/src/...            三个包（不含 build/devel/__pycache__）
#   ├── extras/joy.yaml                  已改造过的两个话题名（目标机覆盖 install 里那份）
#   ├── extras/systemd/*.service         开机自启单元（目标机按需改设备号）
#   └── MANIFEST.txt                     来源/时间/设备号/sha256
set -eu

WS="${WS:-/home/hightorque/robot_mqtt_ws}"
OUT="${1:-/tmp}"
DEVICE="${2:-HT-XXX}"
STAMP=$(date +%Y%m%d-%H%M)
NAME="wondermeet_robot_${DEVICE}_${STAMP}"
STAGE=$(mktemp -d)
trap 'rm -rf "${STAGE}"' EXIT

[ -d "${WS}/src" ] || { echo "找不到 ${WS}/src"; exit 1; }
mkdir -p "${OUT}"

echo "== 1/4 收集源码 =="
mkdir -p "${STAGE}/${NAME}/robot_mqtt_ws"
tar -C "${WS}" -cf - \
    --exclude='*/__pycache__' --exclude='*.pyc' --exclude='*.tmp' --exclude='*/.git' \
    src | tar -C "${STAGE}/${NAME}/robot_mqtt_ws" -xf -

echo "== 2/4 收集 extras =="
mkdir -p "${STAGE}/${NAME}/extras/systemd"
# Mini Pi 的厂商 joy.yaml 只有 install 空间一份（没有 src 副本）
JOY=""
for candidate in \
    /home/hightorque/install/share/sim2real_master/joy.yaml \
    /home/hightorque/sim2real/install/share/sim2real_master/joy.yaml; do
    if [ -f "${candidate}" ]; then
        JOY="${candidate}"
        break
    fi
done
if [ -n "${JOY}" ] && grep -q "/joy_msg_teleop" "${JOY}"; then
    cp "${JOY}" "${STAGE}/${NAME}/extras/joy.yaml"
    echo "   joy.yaml（已改造，来源 ${JOY}）"
else
    echo "[warn] 未找到已改造的 joy.yaml，extras 里不放；目标机用 tools/patch_joy_yaml.sh 改造" >&2
fi
for u in "${WS}"/src/robot_bringup/systemd/*.service; do
    [ -e "${u}" ] || continue
    cp "${u}" "${STAGE}/${NAME}/extras/systemd/"
    echo "   $(basename "${u}")"
done
# 注意：不打包 robot-control.service —— 那是另一个旧项目（workspace/robot_linux.aarch64）的单元，
# 与本工作区无关，拷过去若被 enable 会起错东西。

echo "== 3/4 打 tar.gz =="
TARBALL="${OUT}/${NAME}.tar.gz"
tar -C "${STAGE}" -czf "${TARBALL}" "${NAME}"

echo "== 4/4 生成校验与清单 =="
SHA=$(sha256sum "${TARBALL}" | awk '{print $1}')
cat > "${OUT}/${NAME}.MANIFEST.txt" <<EOF
移植包: ${NAME}.tar.gz
来源主机: $(hostname)  ($(lsb_release -ds 2>/dev/null || echo unknown))
打包时间: $(date -Iseconds)
设备号: ${DEVICE}
文件数: $(tar -tzf "${TARBALL}" | wc -l)
体积: $(du -h "${TARBALL}" | awk '{print $1}')
sha256: ${SHA}
包含: robot_mqtt_ws/src（robot_bringup / robot_control_bridge / robot_mqtt_bridge）
      extras/joy.yaml、extras/systemd/robot-*.service
不含: build/ devel/ __pycache__（目标机重新 catkin_make）
      token（单独传递，chmod 600）
EOF

echo
echo "== 完成 =="
echo "包:   ${TARBALL}"
echo "清单: ${OUT}/${NAME}.MANIFEST.txt"
echo "sha256: ${SHA}"
echo
echo "下一步（目标机）:"
echo "  scp ${TARBALL} hightorque@<新机IP>:/tmp/"
echo "  ssh hightorque@<新机IP> 'cd ~ && tar xzf /tmp/$(basename "${TARBALL}") --strip-components=1'"
echo "  然后按 robot_mqtt_ws/src/robot_bringup/docs/porting.md 走"
