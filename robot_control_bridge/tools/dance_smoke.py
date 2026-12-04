#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dance-1 干跑联调脚本：把整条"平台 -> 桥 -> 动作执行器"链路跑一遍，
但**绝不向机器人发布任何运动/手柄指令**（dry_run 强制打开，并统计发布次数）。

用法（先 source ROS + 本机 sim2real 的 install/setup.bash）：
  source /opt/ros/noetic/setup.bash
  source ~/sim2real/install/setup.bash
  python3 tools/dance_smoke.py

覆盖：
  1. 正常 action/dance-1 -> 零速 -> 状态门控 -> 注入（dry_run 只打日志）-> 有界等待
  2. 动作进行中再来一条 action -> 必须被动作锁丢弃（不并发）
  3. 过期动作 -> 丢弃
  4. 未知 action_id -> 校验层拒绝（不会打挂回调）
  5. 手柄组合键（in-process 喂帧）-> 边沿触发一次，按住不再触发
  6. 断言：本次进程对 /joy_msg_web、/cmd_vel_web 的发布次数为 0
"""

import datetime
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

import rospy  # noqa: E402

NODE = "dance_smoke"


def utc(offset):
    return (
        datetime.datetime.now(datetime.timezone.utc)
        + datetime.timedelta(seconds=offset)
    )


def envelope(secret, inner):
    import control_protocol as proto

    payload = json.dumps(inner, sort_keys=True)
    return json.dumps(
        {"payload": payload, "signature": proto.sign_payload(payload, secret)}
    ).encode("utf-8")


def command(**overrides):
    body = {
        "session_id": "smoke-session-0001",
        "sequence": 1,
        "action": "action",
        "action_id": "dance-1",
        "issued_at": utc(-0.2).isoformat(),
        "expires_at": utc(+10).isoformat(),
    }
    body.update(overrides)
    return {
        "schema": "wondermeet.control.v1",
        "brand": "hightorque",
        "model": "Mini Hi_Plus",
        "device_number": "HT-004-SMOKE",
        "command": body,
    }


def main():
    rospy.init_node(NODE, anonymous=False)
    rospy.set_param("~dry_run", True)
    rospy.set_param("~device_number", "HT-004-SMOKE")
    rospy.set_param("~model", "Mini Hi_Plus")
    rospy.set_param("~mqtt/host", "127.0.0.1")  # 故意连不上，避免干扰生产 broker
    rospy.set_param("~mqtt/port", 1)
    rospy.set_param("~actions/dance_1/duration_s", 3.0)
    rospy.set_param("~actions/dance_1/max_s", 4.0)
    rospy.set_param("~actions/zero_hold_s", 0.2)
    rospy.set_param("~joy/min_interval_ms", 0)
    rospy.set_param("~joy/debounce_ms", 50)

    import control_protocol as proto
    from control_bridge import ControlBridge
    from std_msgs.msg import String

    bridge = ControlBridge()
    assert bridge.dry_run, "dry_run must be forced on for the smoke test"

    # 状态发到私有话题：避免冒充生产心跳，让 mux 误以为主桥还活着（会屏蔽手柄）
    bridge.status_pub = rospy.Publisher(
        "/dance_smoke/status", String, queue_size=1, latch=True
    )

    if "--force-running" in sys.argv:
        # 只在本进程伪造状态门控，用来验证"注入 -> 有界等待"路径（dry_run 下不发布）
        bridge._current_state = lambda: "running"
        print("[mode] state gate forced to 'running' (in-process only)")

    # 统计发布次数：证明本进程没有真的下发任何指令
    publish_counts = {"joy": 0, "cmd": 0, "status": 0}
    orig_joy = bridge.joy_pub.publish
    orig_cmd = bridge.cmd_pub.publish
    orig_status = bridge.status_pub.publish

    def joy_publish(message):
        publish_counts["joy"] += 1
        orig_joy(message)

    def cmd_publish(message):
        publish_counts["cmd"] += 1
        orig_cmd(message)

    def status_publish(message):
        publish_counts["status"] += 1
        orig_status(message)

    bridge.joy_pub.publish = joy_publish
    bridge.cmd_pub.publish = cmd_publish
    bridge.status_pub.publish = status_publish

    bridge.start()
    deadline = time.monotonic() + 8.0
    while bridge._current_state() is None and time.monotonic() < deadline:
        time.sleep(0.2)
    state = bridge._current_state()
    print("\n[1] robot state = %r" % (state,))
    if state != "running":
        print(
            "    WARN: 状态不是 running，动作会被状态机拒绝（这本身也是有效验证），"
            "如需验证正常路径请先把机器人 unlock 到 running。"
        )

    secret = bridge.secret

    print("\n[2] 正常 action/dance-1（dry-run，不会真的触发）")
    bridge._handle_raw(envelope(secret, command(sequence=1)))
    time.sleep(0.9)
    print("    action_busy=%s info=%s" % (bridge.action_busy, bridge.action_info))

    print("\n[3] 动作进行中再来一条（sequence=2），应被动作锁丢弃")
    bridge._handle_raw(envelope(secret, command(sequence=2)))
    time.sleep(0.3)
    print("    action_busy=%s (仍为同一个动作)" % (bridge.action_busy,))

    print("\n[4] 过期动作（expires_at 已过）")
    bridge._handle_raw(
        envelope(
            secret,
            command(
                sequence=3,
                issued_at=utc(-30).isoformat(),
                expires_at=utc(-20).isoformat(),
            ),
        )
    )

    print("\n[5] 未知 action_id=jump-9")
    bridge._handle_raw(envelope(secret, command(sequence=4, action_id="jump-9")))

    print("\n[6] 手柄组合键（in-process 喂帧，不碰 /joy* 话题）")
    detector = bridge.detector
    print("    帧1 combo=on  ->", detector.update(True, 100.0))
    print("    帧2 combo=on  ->", detector.update(True, 100.1))
    print("    帧3 combo=off ->", detector.update(False, 100.2))
    print("    帧4 combo=on  ->", detector.update(True, 100.3))
    print("    stats =", detector.stats())

    # 等第一个动作自然结束
    wait_until = time.monotonic() + 8.0
    while bridge.action_busy and time.monotonic() < wait_until:
        time.sleep(0.1)
    print("\n[7] 第一个动作已结束, action_busy=%s" % (bridge.action_busy,))

    status = json.loads(bridge.last_status) if bridge.last_status else {}
    print("    /control_bridge/status =", json.dumps(status, indent=2, ensure_ascii=False))
    print("    publish counts =", publish_counts)
    assert publish_counts["joy"] == 0, "dry-run 不应向 /joy_msg_web 发布"
    assert publish_counts["cmd"] == 0, "dry-run 不应向 /cmd_vel_web 发布"
    print("\n[OK] 干跑通过：没有向任何运动/手柄话题发布消息")

    bridge.shutdown()


if __name__ == "__main__":
    main()