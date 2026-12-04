#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""群控左转/右转端到端自测（隔离话题，不碰生产运动链路）。

被测对象：control_bridge.py，必须以“自测身份”运行（见下方命令），
所有输出只落 /cmd_vel_web_selftest，cmd_vel_mux 不订阅，机器人不会动。

按 docs/2026-12-04.md §6 的验收用例检查：
  1   按住左转：持续 wz=+1.2、线速度 0；松开 0.8s 内停
  3/4 断流（不发 stop）：本地 800ms 看门狗自动停
  5   群控 forward/backward/left/right：丢弃，不产生前后/横移
  7   已过期 move：丢弃
  9   stop 后到达的旧 move：不重启转向
  12  新 group session + seq=1 的 stop：仍然立即停车
  13  平台时钟偏差：按本地 TTL 兜底，不延长运动

使用（机器人上，2 个终端）：

  # 终端 A：自测桥（dry_run=false 但只发隔离话题）
  source /opt/ros/noetic/setup.bash
  source /home/hightorque/sim2real/install/setup.bash
  source /home/hightorque/robot_mqtt_ws/devel/setup.bash
  export PYTHONPATH=/home/hightorque/sim2real/install/lib/python3/dist-packages:$PYTHONPATH
  cd /home/hightorque/robot_mqtt_ws/src/robot_control_bridge
  python3 scripts/control_bridge.py \
      __name:=control_bridge_selftest \
      _device_number:=HT-999 \
      _topic_prefix:=wondermeet/robot/selftest \
      _topics/cmd_vel_web:=/cmd_vel_web_selftest \
      _topics/joy_msg_web:=/joy_msg_web_selftest \
      _joy/enabled:=false \
      _dry_run:=false \
      /control_bridge/status:=/control_bridge_selftest/status

  # 终端 B：本脚本
  source /opt/ros/noetic/setup.bash
  source /home/hightorque/sim2real/install/setup.bash
  source /home/hightorque/robot_mqtt_ws/devel/setup.bash
  export PYTHONPATH=/home/hightorque/sim2real/install/lib/python3/dist-packages:$PYTHONPATH
  python3 tools/group_turn_selftest.py

退出码 0 = 全部通过；1 = 有用例失败；2 = 环境/桥未就绪。
"""

import argparse
import datetime
import json
import os
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto  # noqa: E402


def iso(offset):
    return (
        datetime.datetime.now(datetime.timezone.utc)
        + datetime.timedelta(seconds=offset)
    ).isoformat()


def load_token(path):
    token = os.environ.get("WONDERMEET_BRIDGE_TOKEN", "").strip()
    if not token and path:
        with open(os.path.expanduser(path), "r") as handle:
            token = handle.read().strip()
    if not token:
        default = os.path.expanduser("~/.config/wondermeet/bridge_token")
        if os.path.isfile(default):
            with open(default, "r") as handle:
                token = handle.read().strip()
    if len(token) < 32:
        raise SystemExit("token missing or shorter than 32 chars")
    return token.encode("utf-8")


def build_inner(session, sequence, action, ttl, device, model,
                issued_offset=0.0, **extra):
    command = {
        "session_id": session,
        "sequence": sequence,
        "action": action,
        "issued_at": iso(issued_offset),
        "expires_at": iso(issued_offset + ttl),
    }
    command.update(extra)
    return {
        "schema": proto.SCHEMA,
        "brand": proto.BRAND,
        "model": model,
        "device_number": device,
        "command": command,
    }


def envelope(inner, secret):
    payload = json.dumps(inner)
    return json.dumps(
        {"payload": payload, "signature": proto.sign_payload(payload, secret)}
    )


class Capture(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.samples = []

    def cb(self, message):
        sample = (
            time.monotonic(),
            float(message.linear.x),
            float(message.linear.y),
            float(message.angular.z),
        )
        with self.lock:
            self.samples.append(sample)

    def reset(self):
        with self.lock:
            self.samples = []

    def snapshot(self):
        with self.lock:
            return list(self.samples)


def is_motion(sample):
    return abs(sample[1]) > 0.05 or abs(sample[2]) > 0.05 or abs(sample[3]) > 0.05


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.1.128")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--device", default="HT-999")
    parser.add_argument("--model", default="Mini Hi_Plus")
    parser.add_argument("--topic", default="")
    parser.add_argument("--cmd-vel-topic", default="/cmd_vel_web_selftest")
    parser.add_argument("--status-topic", default="/control_bridge_selftest/status")
    parser.add_argument("--token-file", default="")
    parser.add_argument("--wait-s", type=float, default=20.0)
    parser.add_argument("--yes", action="store_true",
                        help="allow publishing to a non-selftest topic")
    args = parser.parse_args()

    topic = args.topic or "wondermeet/robot/selftest/%s/control" % args.device
    if "selftest" not in topic and not args.yes:
        raise SystemExit(
            "refusing to publish to %r (not a selftest topic); pass --yes" % topic
        )

    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        raise SystemExit("paho-mqtt not installed")

    secret = load_token(args.token_file)

    rospy.init_node("group_turn_selftest", anonymous=True, disable_signals=True)
    capture = Capture()
    rospy.Subscriber(args.cmd_vel_topic, Twist, capture.cb, queue_size=500)

    status = {"latest": None}
    status_lock = threading.Lock()

    def on_status(message):
        try:
            parsed = json.loads(message.data)
        except ValueError:
            return
        with status_lock:
            status["latest"] = parsed

    rospy.Subscriber(args.status_topic, String, on_status, queue_size=10)

    def latest_status():
        with status_lock:
            return status["latest"]

    def wait_status(predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            current = latest_status()
            if current is not None and predicate(current):
                return current
            time.sleep(0.05)
        return None

    if wait_status(lambda current: True, args.wait_s) is None:
        print("FAIL 未收到状态心跳 %s" % args.status_topic)
        print("     确认自测桥已启动（命令见本脚本头部说明）")
        return 2
    if wait_status(lambda current: current.get("state") == "running", 15.0) is None:
        print("FAIL 机器人状态不是 running（当前 %r），move 会被拒绝"
              % (latest_status() or {}).get("state"))
        return 2

    client = mqtt.Client(client_id="%s-group-selftest" % args.device)
    client.connect(args.host, args.port, keepalive=30)
    client.loop_start()

    def publish(inner):
        client.publish(topic, envelope(inner, secret), qos=1)
        return time.monotonic()

    failures = []
    checks = []

    def check(name, ok, detail=""):
        suffix = ("  " + detail) if detail else ""
        print(("PASS " if ok else "FAIL ") + name + suffix)
        checks.append(name)
        if not ok:
            failures.append(name)

    def send_move(session, seq, direction, ttl=0.8, issued_offset=0.0):
        return publish(
            build_inner(
                session, seq, "move", ttl, args.device, args.model,
                issued_offset=issued_offset,
                direction=direction, speed="default",
            )
        )

    def send_stop(session, seq, issued_offset=0.0):
        return publish(
            build_inner(
                session, seq, "stop", 5.0, args.device, args.model,
                issued_offset=issued_offset,
            )
        )

    try:
        # ---- 1) 按住左转 1.5s（每 220ms 刷新一次）----------------------
        capture.reset()
        session = "group-selftest-turnl-1"
        for seq in range(1, 8):
            send_move(session, seq, "turn_left")
            time.sleep(0.22)
        time.sleep(0.2)
        samples = capture.snapshot()
        moving = [sample for sample in samples if is_motion(sample)]
        turns = [
            sample for sample in moving
            if abs(sample[1]) < 0.02
            and abs(sample[2]) < 0.02
            and abs(sample[3] - 1.2) < 0.05
        ]
        check(
            "1 左转输出 wz=+1.2 且线速度=0",
            bool(turns) and len(turns) == len(moving),
            "move帧=%d/%d" % (len(turns), len(moving)),
        )
        motion_status = wait_status(
            lambda current: current.get("motion") == "turning_left", 1.0
        )
        check("1 状态机 motion=turning_left", motion_status is not None)

        # ---- 2) stop：立即零速（验收 9/12 的 stop 优先级）-------------
        capture.reset()
        t_stop = send_stop(session, 8)
        time.sleep(0.6)
        samples = capture.snapshot()
        zeros = [sample for sample in samples if not is_motion(sample)]
        late_motion = [
            sample for sample in samples
            if sample[0] >= t_stop + 0.12 and is_motion(sample)
        ]
        latency = (zeros[0][0] - t_stop) if zeros else -1.0
        check(
            "9 stop 后 0.4s 内出现零速",
            bool(zeros) and latency <= 0.4,
            "latency=%.0fms" % (latency * 1000.0),
        )
        check("9 stop 后无残余转向", not late_motion)

        # ---- 3) 看门狗：只发一帧 move，断流后 0.8s 自动停 -------------
        capture.reset()
        t_move = send_move("group-selftest-wd-1", 1, "turn_right")
        time.sleep(1.5)
        samples = capture.snapshot()
        moving = [sample for sample in samples if is_motion(sample)]
        first_moving = min([sample[0] for sample in moving] or [0.0])
        last_moving = max([sample[0] for sample in moving] or [0.0])
        window = last_moving - first_moving
        after = [
            sample for sample in samples
            if sample[0] > last_moving + 0.02 and not is_motion(sample)
        ]
        # 运动窗口 = 桥收到 move 后按本地 TTL 计时，不受 MQTT 投递时延影响
        check(
            "3/4 断流后 0.8s 看门狗自动停",
            bool(moving) and 0.55 <= window <= 1.0,
            "motion=%.0fms latency=%.0fms" % (
                window * 1000.0, (first_moving - t_move) * 1000.0
            ),
        )
        check(
            "3/4 停车后保持零速",
            bool(after) and (after[0][0] - last_moving) <= 0.25,
            "zero_after=%.0fms" % (
                (after[0][0] - last_moving) * 1000.0 if after else -1.0
            ),
        )

        # ---- 5) 群控 forward 必须丢弃 --------------------------------
        capture.reset()
        for direction in ("forward", "left"):
            send_move("group-selftest-bad-%s" % direction, 1, direction)
        time.sleep(0.45)
        moving = [sample for sample in capture.snapshot() if is_motion(sample)]
        check("5 群控 forward/left 被丢弃", not moving, "move帧=%d" % len(moving))

        # ---- 9) stop 之后到达的旧 move 不得重启 ----------------------
        send_stop("group-selftest-stop-2", 1)
        time.sleep(0.15)
        capture.reset()
        send_move("group-selftest-late-1", 1, "turn_left", ttl=1.2,
                  issued_offset=-0.4)
        time.sleep(0.5)
        moving = [sample for sample in capture.snapshot() if is_motion(sample)]
        check("9 stop 后迟到的旧 move 被丢弃", not moving, "move帧=%d" % len(moving))

        # 丢弃旧 move 不能把链路卡死：新签发（晚于 stop）的 move 必须恢复转向
        send_move("group-selftest-recover-1", 1, "turn_left")
        time.sleep(0.3)
        moving = [sample for sample in capture.snapshot() if is_motion(sample)]
        check("9 丢弃旧 move 后链路仍可用", bool(moving), "move帧=%d" % len(moving))
        send_stop("group-selftest-recover-1", 2)
        time.sleep(0.4)

        # ---- 7/13) 过期 move 丢弃；平台时钟慢 2s 也不延长运动 --------
        capture.reset()
        send_move("group-selftest-exp-1", 1, "turn_right", ttl=0.1,
                  issued_offset=-2.0)
        time.sleep(0.35)
        moving = [sample for sample in capture.snapshot() if is_motion(sample)]
        check("7/13 过期 move 被丢弃", not moving, "move帧=%d" % len(moving))

        capture.reset()
        t_move = send_move("group-selftest-skew-1", 1, "turn_left", ttl=2.8)
        time.sleep(1.4)
        samples = capture.snapshot()
        moving = [sample for sample in samples if is_motion(sample)]
        first_moving = min([sample[0] for sample in moving] or [0.0])
        last_moving = max([sample[0] for sample in moving] or [0.0])
        window = last_moving - first_moving
        check(
            "13 expires_at 再远也按本地 0.8s 停",
            bool(moving) and window <= 1.0,
            "motion=%.0fms latency=%.0fms" % (
                window * 1000.0, (first_moving - t_move) * 1000.0
            ),
        )

        # ---- 12) stop 之后的新 group 批次可恢复转向 -------------------
        capture.reset()
        send_move("group-selftest-new-1", 1, "turn_right")
        time.sleep(0.35)
        moving = [
            sample for sample in capture.snapshot()
            if is_motion(sample)
            and abs(sample[3] + 1.2) < 0.05
            and abs(sample[1]) < 0.02
        ]
        check("12 stop 后新批次可再次转向", bool(moving), "move帧=%d" % len(moving))

        capture.reset()
        t_stop = send_stop("group-selftest-new-stop", 1)
        time.sleep(0.5)
        samples = capture.snapshot()
        zeros = [sample for sample in samples if not is_motion(sample)]
        late_motion = [
            sample for sample in samples
            if sample[0] >= t_stop + 0.12 and is_motion(sample)
        ]
        check(
            "12 新 group session/seq=1 的 stop 仍生效",
            bool(zeros) and not late_motion,
            "latency=%.0fms" % (
                (zeros[0][0] - t_stop) * 1000.0 if zeros else -1.0
            ),
        )
    finally:
        # 收尾再补一条 stop，确保自测桥零速退出
        try:
            send_stop("group-selftest-teardown", 1)
        except Exception:
            pass
        time.sleep(0.2)
        client.loop_stop()
        client.disconnect()
        rospy.signal_shutdown("selftest done")

    print("")
    if failures:
        print("结果：%d/%d 项失败" % (len(failures), len(checks)))
        return 1
    print("结果：全部通过（%d 项检查）" % len(checks))
    return 0


if __name__ == "__main__":
    sys.exit(main())
