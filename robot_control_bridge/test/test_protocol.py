#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""control_protocol 纯函数单测（不依赖 ROS / MQTT）。

运行：
  cd src/robot_control_bridge && python3 -m unittest discover -s test -v
"""

import datetime
import hashlib
import hmac
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto  # noqa: E402

SECRET = b"x" * 48
DEVICE = "HT-004"
MODEL = "Mini Hi_Plus"


def utc(offset_seconds):
    return (
        datetime.datetime.now(datetime.timezone.utc)
        + datetime.timedelta(seconds=offset_seconds)
    )


def inner(**overrides):
    command = {
        "session_id": "sess-0001-abcd",
        "sequence": 1,
        "action": "move",
        "issued_at": utc(-1).isoformat(),
        "expires_at": utc(+5).isoformat(),
        "direction": "forward",
        "speed": "default",
    }
    command.update(overrides)
    return {
        "schema": proto.SCHEMA,
        "brand": proto.BRAND,
        "model": MODEL,
        "device_number": DEVICE,
        "command": command,
    }


def envelope(payload_obj=None, secret=SECRET, payload_str=None):
    if payload_str is None:
        payload_str = json.dumps(payload_obj)
    signature = hmac.new(
        secret, payload_str.encode("utf-8"), hashlib.sha256
    ).hexdigest()
    return json.dumps({"payload": payload_str, "signature": signature})


class EnvelopeTests(unittest.TestCase):
    def test_valid_envelope_roundtrip(self):
        body = inner()
        parsed, payload_str = proto.verify_envelope(envelope(body), SECRET)
        self.assertEqual(parsed, body)
        self.assertEqual(payload_str, json.dumps(body))

    def test_bad_signature_rejected(self):
        raw = envelope(inner())
        obj = json.loads(raw)
        obj["signature"] = "0" * 64
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.verify_envelope(json.dumps(obj), SECRET)
        self.assertEqual(ctx.exception.code, "bad_signature")

    def test_wrong_secret_rejected(self):
        with self.assertRaises(proto.ProtocolError):
            proto.verify_envelope(envelope(inner()), b"y" * 48)

    def test_payload_tampered_rejected(self):
        body = inner()
        raw = json.loads(envelope(body))
        raw["payload"] = raw["payload"].replace("forward", "backward")
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.verify_envelope(json.dumps(raw), SECRET)
        self.assertEqual(ctx.exception.code, "bad_signature")

    def test_oversize_rejected(self):
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.verify_envelope('{"payload":"x","signature":"y"}', SECRET, max_bytes=8)
        self.assertEqual(ctx.exception.code, "too_large")

    def test_not_json_rejected(self):
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.verify_envelope("not json", SECRET)
        self.assertEqual(ctx.exception.code, "bad_envelope")

    def test_payload_not_object(self):
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.verify_envelope(envelope(payload_str="[1,2]"), SECRET)
        self.assertEqual(ctx.exception.code, "bad_json")


class ValidateTests(unittest.TestCase):
    def test_valid_move(self):
        command = proto.validate_command(inner(), DEVICE, model=MODEL)
        self.assertEqual(command["action"], "move")
        self.assertEqual(command["direction"], "forward")

    def test_valid_stop_without_direction(self):
        body = inner(
            action="stop",
            direction=None,
            speed=None,
            session_id=proto.EMERGENCY_SESSION,
            sequence=0,
        )
        command = body["command"]
        command.pop("direction")
        command.pop("speed")
        self.assertEqual(
            proto.validate_command(body, DEVICE, model=MODEL)["action"], "stop"
        )

    def test_state_requires_state_and_no_direction(self):
        body = inner(action="state", state="stand")
        body["command"].pop("direction")
        body["command"].pop("speed")
        self.assertEqual(
            proto.validate_command(body, DEVICE, model=MODEL)["state"], "stand"
        )
        body["command"]["direction"] = "forward"
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, DEVICE, model=MODEL)
        self.assertEqual(ctx.exception.code, "bad_command")

    def test_move_rejects_state(self):
        body = inner(state="stand")
        with self.assertRaises(proto.ProtocolError):
            proto.validate_command(body, DEVICE, model=MODEL)

    def test_stop_rejects_extra_fields(self):
        body = inner(action="stop")
        with self.assertRaises(proto.ProtocolError):
            proto.validate_command(body, DEVICE, model=MODEL)

    def test_schema_brand_model_device_mismatch(self):
        for key, value in (
            ("schema", "wondermeet.control.v2"),
            ("brand", "other"),
            ("model", "Mini Pi"),
            ("device_number", "HQ-999"),
        ):
            body = inner()
            body[key] = value
            with self.assertRaises(proto.ProtocolError) as ctx:
                proto.validate_command(body, DEVICE, model=MODEL)
            self.assertIn(
                ctx.exception.code,
                ("bad_schema", "bad_brand", "bad_model", "bad_device"),
            )

    def test_bad_action_and_direction(self):
        for overrides, code in (
            ({"action": "walk"}, "bad_action"),
            ({"direction": "up"}, "bad_direction"),
            ({"speed": "0.5"}, "bad_speed"),
            ({"state": "stand"}, "bad_command"),
        ):
            body = inner(**overrides)
            with self.assertRaises(proto.ProtocolError) as ctx:
                proto.validate_command(body, DEVICE, model=MODEL)
            self.assertEqual(ctx.exception.code, code)

    def test_bad_session_and_sequence(self):
        for overrides, code in (
            ({"session_id": "short"}, "bad_session"),
            ({"session_id": "x" * 65}, "bad_session"),
            ({"sequence": -1}, "bad_sequence"),
            ({"sequence": 2 ** 31}, "bad_sequence"),
            ({"sequence": 1.5}, "bad_sequence"),
        ):
            body = inner(**overrides)
            with self.assertRaises(proto.ProtocolError) as ctx:
                proto.validate_command(body, DEVICE, model=MODEL)
            self.assertEqual(ctx.exception.code, code)

    def test_expires_before_issued(self):
        body = inner(issued_at=utc(+5).isoformat(), expires_at=utc(0).isoformat())
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, DEVICE, model=MODEL)
        self.assertEqual(ctx.exception.code, "bad_time")

    def test_naive_timestamp_rejected(self):
        body = inner(issued_at="2026-11-30T06:00:00")
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, DEVICE, model=MODEL)
        self.assertEqual(ctx.exception.code, "bad_time")


class TtlTests(unittest.TestCase):
    def test_remaining_capped_by_ttl(self):
        future = utc(+10)
        self.assertAlmostEqual(proto.remaining_ttl(future, 0.8), 0.8, places=2)

    def test_remaining_capped_by_expiry(self):
        future = utc(+0.5)
        self.assertLessEqual(proto.remaining_ttl(future, 30.0), 0.5)

    def test_expired(self):
        self.assertLess(proto.remaining_ttl(utc(-1), 0.8), 0.0)


class MappingTests(unittest.TestCase):
    SPEEDS = {"forward": 0.3, "backward": 0.25, "strafe": 0.2, "turn": 0.5}

    def test_direction_signs(self):
        self.assertEqual(proto.direction_to_twist("forward", self.SPEEDS), (0.3, 0.0, 0.0))
        self.assertEqual(proto.direction_to_twist("backward", self.SPEEDS), (-0.25, 0.0, 0.0))
        self.assertEqual(proto.direction_to_twist("left", self.SPEEDS), (0.0, 0.2, 0.0))
        self.assertEqual(proto.direction_to_twist("right", self.SPEEDS), (0.0, -0.2, 0.0))
        self.assertEqual(proto.direction_to_twist("turn_left", self.SPEEDS), (0.0, 0.0, 0.5))
        self.assertEqual(proto.direction_to_twist("turn_right", self.SPEEDS), (0.0, 0.0, -0.5))

    def test_unknown_direction(self):
        with self.assertRaises(proto.ProtocolError):
            proto.direction_to_twist("up", self.SPEEDS)

    def test_joy_pulse_shapes(self):
        fields, repeat = proto.joy_pulse_for_state("stand")
        self.assertEqual((fields["lt"], fields["rt"], fields["start"], repeat), (-1.0, -1.0, 1.0, 1))
        fields, repeat = proto.joy_pulse_for_state("crouch")
        self.assertEqual((fields["rb"], repeat), (1.0, 1))
        for state in ("unlock", "lock"):
            fields, repeat = proto.joy_pulse_for_state(state)
            self.assertEqual((fields["lb"], repeat), (1.0, 2))

    def test_mask_session(self):
        self.assertNotIn("sess-0001-abcd", proto.mask_session("sess-0001-abcd"))


if __name__ == "__main__":
    unittest.main()