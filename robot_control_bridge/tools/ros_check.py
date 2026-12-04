#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS 侧只读自检：话题存在性、发布/订阅者数量、消息类型、状态缓存。

只读，不发布、不调用服务。用法：
  python3 tools/ros_check.py
"""

import os
import sys

import rosgraph
import rospkg

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto  # noqa: E402

CHECK_TOPICS = [
    "/sim2real_state_info",
    "/cmd_vel",
    "/joy_msg",
    "/joy",
    "/cmd_vel_web",
    "/joy_msg_web",
    "/cmd_vel_mux_dryrun",
    "/joy_msg_mux_dryrun",
    "/control_bridge/status",
]


def topic_table():
    master = rosgraph.Master("/ros_check")
    pubs, subs, _services = master.getSystemState()
    table = {}
    for name, nodes in pubs:
        table.setdefault(name, {"pubs": [], "subs": []})["pubs"] = list(nodes)
    for name, nodes in subs:
        table.setdefault(name, {"pubs": [], "subs": []})["subs"] = list(nodes)
    return table


def main():
    try:
        master = rosgraph.Master("/ros_check")
        master.getPid()
    except Exception as exc:
        print("[fail] ROS master unreachable: %s" % exc)
        return 1

    print("[ok] ros master reachable")
    table = topic_table()
    for topic in CHECK_TOPICS:
        entry = table.get(topic)
        if entry is None:
            print("[--] %-26s absent" % topic)
            continue
        print(
            "[ok] %-26s pubs=%s subs=%s"
            % (topic, entry["pubs"] or "-", entry["subs"] or "-")
        )

    try:
        from sim2real_msg.msg import Joy

        fields = [f for f in Joy.__slots__ if f != "header"]
        print("[ok] sim2real_msg.Joy importable fields=%d" % len(fields))
    except Exception as exc:
        print("[fail] sim2real_msg import failed: %s" % exc)

    try:
        package = rospkg.RosPack().get_path("sim2real_master")
        print("[ok] sim2real_master at %s" % package)
    except Exception as exc:
        print("[warn] sim2real_master package not found: %s" % exc)

    token = os.environ.get("WONDERMEET_BRIDGE_TOKEN", "").strip()
    print("[ok] token in env: %s" % ("yes" if len(token) >= 32 else "no"))
    print("[ok] protocol constants: schema=%s brand=%s" % (proto.SCHEMA, proto.BRAND))
    return 0


if __name__ == "__main__":
    sys.exit(main())