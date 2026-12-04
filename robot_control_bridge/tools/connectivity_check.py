#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""只读连通性自检：连 Broker、订阅 control 话题、验签+校验，不发布任何报文。

用法：
  python3 tools/connectivity_check.py --seconds 20
  python3 tools/connectivity_check.py --device HT-004 --host 192.168.1.128
"""

import argparse
import json
import os
import socket
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto  # noqa: E402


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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", default=os.environ.get("WONDERMEET_DEVICE", "HT-004"))
    parser.add_argument("--model", default=os.environ.get("WONDERMEET_MODEL", "Mini Hi_Plus"))
    parser.add_argument("--host", default="192.168.1.128")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--prefix", default="wondermeet/robot")
    parser.add_argument("--token-file", default="")
    parser.add_argument("--seconds", type=float, default=15.0)
    args = parser.parse_args()

    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        raise SystemExit("paho-mqtt not installed")

    secret = load_token(args.token_file)
    topic = "%s/%s/control" % (args.prefix, args.device)

    sock = socket.create_connection((args.host, args.port), timeout=5)
    sock.close()
    print("[ok] tcp %s:%d reachable" % (args.host, args.port))
    print("[..] subscribe %s (qos1, read-only, no publish)" % topic)

    stats = {"messages": 0, "valid": 0, "rejected": 0}

    def on_connect(client, userdata, flags, rc):
        print("[ok] mqtt connected rc=%s" % rc)
        client.subscribe(topic, qos=1)

    def on_subscribe(client, userdata, mid, granted_qos):
        print("[ok] subscribed mid=%s qos=%s" % (mid, granted_qos))

    def on_message(client, userdata, message):
        stats["messages"] += 1
        try:
            inner, _payload = proto.verify_envelope(message.payload, secret)
            command = proto.validate_command(
                inner, args.device, model=args.model
            )
            stats["valid"] += 1
            print(
                "[msg] #%d valid action=%s seq=%s session=%s state=%s dir=%s"
                % (
                    stats["messages"],
                    command["action"],
                    command["sequence"],
                    proto.mask_session(command["session_id"]),
                    command["state"],
                    command["direction"],
                )
            )
        except proto.ProtocolError as exc:
            stats["rejected"] += 1
            print("[msg] #%d rejected code=%s: %s" % (stats["messages"], exc.code, exc))

    client = mqtt.Client(client_id="%s-control-check" % args.device)
    user = os.environ.get("WONDERMEET_MQTT_USERNAME", "").strip()
    if user:
        client.username_pw_set(user, os.environ.get("WONDERMEET_MQTT_PASSWORD", ""))
    client.on_connect = on_connect
    client.on_subscribe = on_subscribe
    client.on_message = on_message
    client.reconnect_delay_set(min_delay=1, max_delay=10)
    client.connect(args.host, args.port, keepalive=30)
    client.loop_start()
    try:
        time.sleep(args.seconds)
    finally:
        client.loop_stop()
        client.disconnect()

    print(
        "[done] messages=%d valid=%d rejected=%d"
        % (stats["messages"], stats["valid"], stats["rejected"])
    )
    print("[note] this tool never publishes to the control topic")
    return 0


if __name__ == "__main__":
    sys.exit(main())