#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""群控左转/右转（2026-12-04）纯逻辑单测。

运行：
  cd src/robot_control_bridge && python3 -m unittest discover -s test -v
"""

import datetime
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto  # noqa: E402

NOW = datetime.datetime(2026, 12, 4, 5, 0, 0, tzinfo=datetime.timezone.utc)
MOVE_TTL = 0.8


def at(offset):
    return NOW + datetime.timedelta(seconds=offset)


def move(direction="turn_left", session="group-selftest-0001", seq=1,
         issued_offset=0.0, expires_offset=0.8):
    return {
        "session_id": session,
        "sequence": seq,
        "action": "move",
        "issued_at": at(issued_offset),
        "expires_at": at(expires_offset),
        "direction": direction,
    }


class GroupSessionTest(unittest.TestCase):
    def test_group_prefix(self):
        self.assertTrue(proto.is_group_session("group-abc-123"))
        self.assertFalse(proto.is_group_session("web-abc-123"))
        self.assertFalse(proto.is_group_session("group"))
        self.assertFalse(proto.is_group_session(None))

    def test_group_directions(self):
        self.assertTrue(proto.is_group_direction("turn_left"))
        self.assertTrue(proto.is_group_direction("turn_right"))
        for direction in ("forward", "backward", "left", "right"):
            self.assertFalse(proto.is_group_direction(direction), direction)


class EvaluateMoveTest(unittest.TestCase):
    def test_group_turn_allowed(self):
        reason, remaining = proto.evaluate_move(move("turn_left"), MOVE_TTL, now=NOW)
        self.assertIsNone(reason)
        self.assertAlmostEqual(remaining, 0.8)

    def test_group_forward_rejected(self):
        for direction in ("forward", "backward", "left", "right"):
            reason, remaining = proto.evaluate_move(
                move(direction), MOVE_TTL, now=NOW
            )
            self.assertEqual(reason, "group_direction", direction)
            self.assertEqual(remaining, 0.0)

    def test_single_robot_forward_not_restricted(self):
        reason, _ = proto.evaluate_move(
            move("forward", session="web-selftest-0001"), MOVE_TTL, now=NOW
        )
        self.assertIsNone(reason)

    def test_turn_only_can_be_disabled(self):
        reason, _ = proto.evaluate_move(
            move("forward"), MOVE_TTL, turn_only_group=False, now=NOW
        )
        self.assertIsNone(reason)

    def test_expired_rejected(self):
        reason, _ = proto.evaluate_move(
            move(issued_offset=-2.0, expires_offset=-1.0), MOVE_TTL, now=NOW
        )
        self.assertEqual(reason, "expired")

    def test_local_ttl_caps_expiry(self):
        # 平台 expires_at 还有 5s，机器人仍按本地 0.8s 看门狗兜底
        reason, remaining = proto.evaluate_move(
            move(expires_offset=5.0), MOVE_TTL, now=NOW
        )
        self.assertIsNone(reason)
        self.assertAlmostEqual(remaining, 0.8)

    def test_clock_skew_uses_earlier_bound(self):
        # 平台时钟慢 2s：expires_at 看起来还有 2.8s，本地仍按 0.8s 停车
        reason, remaining = proto.evaluate_move(
            move(expires_offset=2.8), MOVE_TTL, now=NOW
        )
        self.assertIsNone(reason)
        self.assertAlmostEqual(remaining, 0.8)
        # 平台时钟快 2s：expires_at 相对本地已过期 -> 丢弃
        reason, _ = proto.evaluate_move(
            move(expires_offset=-2.0), MOVE_TTL, now=NOW
        )
        self.assertEqual(reason, "expired")

    def test_move_after_stop_rejected(self):
        stop = at(-1.0)
        for issued in (-1.5, -1.0):
            reason, _ = proto.evaluate_move(
                move(issued_offset=issued, expires_offset=1.0),
                MOVE_TTL,
                stop,
                now=NOW,
            )
            self.assertEqual(reason, "after_stop", issued)

    def test_move_after_stop_accepted(self):
        reason, _ = proto.evaluate_move(
            move(issued_offset=-0.5), MOVE_TTL, at(-1.0), now=NOW
        )
        self.assertIsNone(reason)


class TurnTwistTest(unittest.TestCase):
    SPEEDS = {"forward": 0.35, "backward": 0.35, "strafe": 0.45, "turn": 1.2}

    def test_turn_is_pure_yaw(self):
        self.assertEqual(
            proto.direction_to_twist("turn_left", self.SPEEDS), (0.0, 0.0, 1.2)
        )
        self.assertEqual(
            proto.direction_to_twist("turn_right", self.SPEEDS), (0.0, 0.0, -1.2)
        )


if __name__ == "__main__":
    unittest.main()
