#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给控制桥做端到端联调用的"假平台"：按 wondermeet.control.v1 发布签名报文。

默认发到隔离话题（不会碰到生产 control 话题），只有在显式 --topic 时才会
发到别处；本工具只用于机器人侧自测。

用法：
  python3 tools/fake_platform.py --preset basic
  python3 tools/fake_platform.py --topic wondermeet/robot/HT-004/control --preset basic --yes
"""

import argparse
import datetime
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto  # noqa: E402

DEFAULT_TOPIC = "wondermeet/robot/selftest/HT-004/control"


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


def iso(offset):
    return (
        datetime.datetime.now(datetime.timezone.utc)
        + datetime.timedelta(seconds=offset)
    ).isoformat()


def build_inner(session, sequence, action, ttl, device, model, **extra):
    command = {
        "session_id": session,
        "sequence": sequence,
        "action": action,
        "issued_at": iso(0),
        "expires_at": iso(ttl),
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
    return json.dumps({"payload": payload, "signature": proto.sign_payload(payload, secret)})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.1.128")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--device", default="HT-004")
    parser.add_argument("--model", default="Mini Hi_Plus")
    parser.add_argument("--topic", default=DEFAULT_TOPIC)
    parser.add_argument("--token-file", default="")
    parser.add_argument(
        "--preset",
        default="basic",
        choices=("basic", "bad-signature", "expired-move", "stale", "stop-only", "stand-only"),
    )
    parser.add_argument("--session", default="selftest-0001-abcd")
    parser.add_argument("--yes", action="store_true", help="allow publishing to a non-selftest topic")
    args = parser.parse_args()

    if "selftest" not in args.topic and not args.yes:
        raise SystemExit(
            "refusing to publish to %s (not a selftest topic); pass --yes if you really mean it"
            % args.topic
        )

    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        raise SystemExit("paho-mqtt not installed")

    secret = load_token(args.token_file)
    client = mqtt.Client(client_id="%s-fake-platform" % args.device)
    client.connect(args.host, args.port, keepalive=30)
    client.loop_start()

    messages = []
    seq = 1
    if args.preset == "basic":
        messages = [
            ("move forward while standby (expect reject)", build_inner(args.session, seq, "move", 0.8, args.device, args.model, direction="forward", speed="default")),
            ("state stand", build_inner(args.session, seq + 1, "state", 30, args.device, args.model, state="stand")),
            ("stop", build_inner(args.session, seq + 2, "stop", 5, args.device, args.model)),
        ]
    elif args.preset == "stand-only":
        messages = [("state stand (expect stand up)", build_inner(args.session, 1, "state", 30, args.device, args.model, state="stand"))]
    elif args.preset == "stop-only":
        messages = [("stop (expect zero velocity + session end)", build_inner(args.session, 1, "stop", 5, args.device, args.model))]
    elif args.preset == "bad-signature":
        inner = build_inner(args.session, seq, "move", 0.8, args.device, args.model, direction="forward", speed="default")
        raw = json.loads(envelope(inner, secret))
        raw["signature"] = "0" * 64
        messages = [("bad signature (expect reject)", json.loads(json.dumps(inner)), json.dumps(raw))]
    elif args.preset == "expired-move":
        inner = build_inner(args.session, seq, "move", 0.8, args.device, args.model, direction="forward", speed="default")
        inner["command"]["issued_at"] = iso(-10)
        inner["command"]["expires_at"] = iso(-5)
        messages = [("expired move (expect TTL drop)", inner)]
    else:  # stale
        messages = [
            ("seq 10", build_inner(args.session, 10, "move", 0.8, args.device, args.model, direction="forward", speed="default")),
            ("seq 9 stale (expect drop)", build_inner(args.session, 9, "move", 0.8, args.device, args.model, direction="forward", speed="default")),
        ]

    for item in messages:
        label, inner = item[0], item[1]
        raw = item[2] if len(item) > 2 else envelope(inner, secret)
        print("[pub] %s -> %s" % (label, args.topic))
        client.publish(args.topic, raw, qos=1)
        time.sleep(0.8)

    time.sleep(1.0)
    client.loop_stop()
    client.disconnect()
    print("[done] sent %d message(s)" % len(messages))
    return 0


if __name__ == "__main__":
    sys.exit(main())