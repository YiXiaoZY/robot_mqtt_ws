#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Mini Pi 四姿态动作 + 控制协议面收缩的单元测试。

覆盖：
- 四个状态量 stand/unlock/lock/crouch 的手柄脉冲形状与条数
  （所有姿态脉冲都带 lt=rt=-1，这是厂商 joy_teleop 的"无扳机"约定）
- action 只允许 move/state/stop（dance-1 已从协议删除）
- move 的 TTL / 停车后保护
- fsm 运行态映射（5/6/7 才是 running）
"""

import datetime
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto


def iso(value):
    return value.isoformat()


class StateMappingTest(unittest.TestCase):
    def test_states_are_the_four_postures(self):
        self.assertEqual(proto.STATES, ("stand", "unlock", "lock", "crouch"))
        self.assertEqual(
            proto.STATE_LABELS,
            {"stand": "站立", "unlock": "解锁", "lock": "锁定", "crouch": "蹲下"},
        )

    def test_stand_press_start_once(self):
        self.assertEqual(
            proto.joy_pulse_for_state("stand"),
            ({"lt": -1.0, "rt": -1.0, "start": 1.0}, 1),
        )

    def test_crouch_press_rb_once(self):
        self.assertEqual(
            proto.joy_pulse_for_state("crouch"),
            ({"lt": -1.0, "rt": -1.0, "rb": 1.0}, 1),
        )

    def test_unlock_lock_press_lb_twice(self):
        # lb 用静态 lastSwitched 做沿检测：发两条恰好翻转一次
        for state in ("unlock", "lock"):
            self.assertEqual(
                proto.joy_pulse_for_state(state),
                ({"lt": -1.0, "rt": -1.0, "lb": 1.0}, 2),
            )

    def test_unknown_state_rejected(self):
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.joy_pulse_for_state("dance")
        self.assertEqual(ctx.exception.code, "bad_state")

    def test_fsm_executing_modes_are_running(self):
        self.assertEqual(sorted(proto.FSM_EXECUTING_STATES), [5, 6, 7])
        for code in (5, 6, 7):
            self.assertEqual(proto.FSM_EXECUTING_STATES[code], "running")


class CommandSurfaceTest(unittest.TestCase):
    def setUp(self):
        self.now = datetime.datetime.now(datetime.timezone.utc)
        self.device = "HT-001"
        self.model = "Mini Pi"

    def _inner(self, **overrides):
        command = {
            "session_id": "session-0001",
            "sequence": 1,
            "action": "move",
            "issued_at": iso(self.now),
            "expires_at": iso(self.now + datetime.timedelta(seconds=3)),
            "direction": "forward",
            "speed": "default",
        }
        command.update(overrides)
        return {
            "schema": proto.SCHEMA,
            "brand": proto.BRAND,
            "model": self.model,
            "device_number": self.device,
            "command": command,
        }

    def test_valid_move(self):
        command = proto.validate_command(self._inner(), self.device, model=self.model)
        self.assertEqual(command["direction"], "forward")
        self.assertIsNone(command["state"])

    def test_action_is_rejected(self):
        body = self._inner(action="action", action_id="dance-1")
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, self.device, model=self.model)
        self.assertEqual(ctx.exception.code, "bad_action")

    def test_all_four_states_accepted(self):
        for state in proto.STATES:
            body = self._inner(action="state", state=state)
            del body["command"]["direction"]
            del body["command"]["speed"]
            command = proto.validate_command(body, self.device, model=self.model)
            self.assertEqual(command["state"], state)

    def test_state_rejects_unknown(self):
        body = self._inner(action="state", state="dance")
        del body["command"]["direction"]
        del body["command"]["speed"]
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, self.device, model=self.model)
        self.assertEqual(ctx.exception.code, "bad_state")

    def test_move_requires_known_direction(self):
        body = self._inner(direction="turn_left_up")
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, self.device, model=self.model)
        self.assertEqual(ctx.exception.code, "bad_direction")

    def test_move_requires_default_speed(self):
        body = self._inner(speed="fast")
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, self.device, model=self.model)
        self.assertEqual(ctx.exception.code, "bad_speed")

    def test_model_mismatch(self):
        body = self._inner()
        body["model"] = "Mini Hi_Plus"
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(body, self.device, model=self.model)
        self.assertEqual(ctx.exception.code, "bad_model")


class EvaluateMoveTest(unittest.TestCase):
    def setUp(self):
        self.now = datetime.datetime.now(datetime.timezone.utc)
        self.command = {
            "action": "move",
            "direction": "forward",
            "issued_at": self.now - datetime.timedelta(seconds=1),
            "expires_at": self.now + datetime.timedelta(seconds=5),
        }

    def test_ok(self):
        reason, remaining = proto.evaluate_move(self.command, move_ttl=0.8)
        self.assertIsNone(reason)
        self.assertGreater(remaining, 0)

    def test_expired(self):
        command = dict(self.command)
        command["expires_at"] = self.now - datetime.timedelta(seconds=2)
        reason, remaining = proto.evaluate_move(command, move_ttl=0.8)
        self.assertEqual(reason, "expired")
        self.assertEqual(remaining, 0.0)

    def test_after_stop(self):
        stop_at = self.now - datetime.timedelta(seconds=0.2)
        reason, _remaining = proto.evaluate_move(
            self.command, move_ttl=0.8, last_stop_issued_at=stop_at
        )
        self.assertEqual(reason, "after_stop")

    def test_stop_is_always_ok(self):
        command = dict(self.command, action="stop")
        del command["direction"]
        reason, remaining = proto.evaluate_move(command, move_ttl=0.8)
        self.assertIsNone(reason)


if __name__ == "__main__":
    unittest.main()
