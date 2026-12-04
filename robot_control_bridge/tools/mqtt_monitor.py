#!/usr/bin/env python3
"""只读监听平台下发的控制报文（不发布任何消息）。

用法:
    python3 tools/mqtt_monitor.py                 # 默认生产话题
    python3 tools/mqtt_monitor.py --duration 60

输出示例:
    16:57:08.912 move forward  seq=142 ttl=0.78 left=0.30
    16:57:09.101 stop           seq=143
"""
from __future__ import print_function

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import control_protocol as proto  # noqa: E402


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default=os.environ.get("WONDERMEET_MQTT_HOST", "192.168.1.128"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("WONDERMEET_MQTT_PORT", "1883")))
    parser.add_argument("--device", default="HT-004")
    parser.add_argument("--prefix", default=os.environ.get("WONDERMEET_MQTT_TOPIC_PREFIX", "wondermeet/robot"))
    parser.add_argument("--token-file", default=None)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--raw", action="store_true", help="打印验签失败时的原始字节")
    args = parser.parse_args()

    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        raise SystemExit("paho-mqtt not installed")

    secret = os.environ.get("WONDERMEET_BRIDGE_TOKEN", "").strip()
    if not secret:
        token_path = os.path.expanduser(args.token_file or "~/.config/wondermeet/bridge_token")
        with open(token_path, "r", encoding="utf-8") as token_file:
            secret = token_file.readline().rstrip("\r\n")
    topic = "{}/{}/control".format(args.prefix, args.device)

    def on_message(_client, _userdata, message):
        stamp = time.strftime("%H:%M:%S", time.localtime()) + ".%03d" % (
            int(time.time() * 1000) % 1000
        )
        try:
            inner, _payload = proto.verify_envelope(message.payload, secret)
            cmd = inner["command"]
            action = cmd["action"]
            extra = ""
            if action == "move":
                extra = " direction=%s speed=%s" % (cmd.get("direction"), cmd.get("speed"))
            elif action == "state":
                extra = " state=%s" % cmd.get("state")
            print(
                "%s %-6s%-30s seq=%-4s session=%s issued=%s expires=%s%s"
                % (
                    stamp,
                    action,
                    "",
                    cmd.get("sequence"),
                    proto.mask_session(cmd.get("session_id", "")),
                    cmd.get("issued_at"),
                    cmd.get("expires_at"),
                    extra,
                )
                + ((" raw=%r" % message.payload) if args.raw else ""),
                flush=True,
            )
        except Exception as exc:  # 只读监听，任何异常都只打印
            print("%s REJECT %s payload=%r" % (stamp, exc, message.payload[:200]), flush=True)

    client = mqtt.Client(client_id="%s-monitor-%d" % (args.device, os.getpid()))
    client.on_message = on_message
    client.connect(args.host, args.port, keepalive=30)
    client.subscribe(topic, qos=1)
    client.loop_start()
    print("listening %s for %.0fs (read-only, no publish)" % (topic, args.duration), flush=True)
    try:
        time.sleep(args.duration)
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
