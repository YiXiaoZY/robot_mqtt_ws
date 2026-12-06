#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dance-1（action 指令 + 手柄组合键）纯逻辑单测，不依赖 ROS / MQTT。

运行：
  cd src/robot_control_bridge && python3 -m unittest discover -s test -v
"""

import datetime
import os
import sys
import unittest

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts")
)

import control_protocol as proto  # noqa: E402
from joy_combo import ComboDetector, RawJoyAdapter  # noqa: E402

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
        "sequence": 3,
        "action": "action",
        "action_id": "dance-1",
        "issued_at": utc(-0.2).isoformat(),
        "expires_at": utc(+10).isoformat(),
    }
    command.update(overrides)
    return {
        "schema": proto.SCHEMA,
        "brand": proto.BRAND,
        "model": MODEL,
        "device_number": DEVICE,
        "command": command,
    }


class FakeJoy(object):
    def __init__(self, **fields):
        for name in (
            "l_horizontal",
            "l_vertical",
            "lt",
            "r_horizontal",
            "r_vertical",
            "rt",
            "dpad_horizontal",
            "dpad_vertical",
            "a",
            "b",
            "x",
            "y",
            "lb",
            "rb",
            "back",
            "start",
            "center",
            "L",
            "R",
        ):
            setattr(self, name, 0.0)
        for name, value in fields.items():
            setattr(self, name, float(value))


def combo_joy(**overrides):
    fields = {"lt": -1.0, "rt": -1.0, "dpad_vertical": 1.0}
    fields.update(overrides)
    return FakeJoy(**fields)


class ValidateActionTest(unittest.TestCase):
    def test_accepts_dance1(self):
        command = proto.validate_command(inner(), DEVICE, model=MODEL)
        self.assertEqual(command["action"], proto.ACTION_ACTION)
        self.assertEqual(command["action_id"], "dance-1")
        self.assertIsNone(command["direction"])
        self.assertIsNone(command["state"])

    def test_rejects_unknown_action_id(self):
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(
                inner(action_id="jump-9"), DEVICE, model=MODEL
            )
        self.assertEqual(ctx.exception.code, "bad_action_id")

    def test_rejects_missing_action_id(self):
        payload = inner()
        payload["command"].pop("action_id")
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(payload, DEVICE, model=MODEL)
        self.assertEqual(ctx.exception.code, "bad_action_id")

    def test_rejects_action_with_direction_or_state(self):
        for extra in ({"direction": "forward"}, {"state": "stand"}):
            payload = inner()
            payload["command"].update(extra)
            with self.assertRaises(proto.ProtocolError) as ctx:
                proto.validate_command(payload, DEVICE, model=MODEL)
            self.assertEqual(ctx.exception.code, "bad_command")

    def test_rejects_action_id_on_other_actions(self):
        for action in ("move", "state", "stop"):
            payload = inner(action=action, direction="forward", state=None)
            if action == "state":
                payload["command"].pop("direction")
                payload["command"]["state"] = "stand"
            with self.assertRaises(proto.ProtocolError) as ctx:
                proto.validate_command(payload, DEVICE, model=MODEL)
            self.assertEqual(ctx.exception.code, "bad_command")

    def test_action_rejects_non_default_speed(self):
        with self.assertRaises(proto.ProtocolError) as ctx:
            proto.validate_command(
                inner(speed="boost"), DEVICE, model=MODEL
            )
        self.assertEqual(ctx.exception.code, "bad_speed")

    def test_action_ttl_capped_and_expired(self):
        now = datetime.datetime.now(datetime.timezone.utc)
        self.assertAlmostEqual(
            proto.action_ttl(now + datetime.timedelta(seconds=60), now=now), 10.0
        )
        self.assertAlmostEqual(
            proto.action_ttl(now + datetime.timedelta(seconds=2.5), now=now), 2.5
        )
        self.assertLessEqual(
            proto.action_ttl(now - datetime.timedelta(seconds=1), now=now), 0.0
        )


class DanceComboTest(unittest.TestCase):
    def test_injection_fields(self):
        self.assertEqual(
            proto.dance1_joy_fields(),
            {"lt": -1.0, "rt": -1.0, "dpad_vertical": 1.0},
        )

    def test_detects_exact_combo(self):
        self.assertTrue(proto.is_dance_combo(combo_joy()))

    def test_rejects_partial_combo(self):
        self.assertFalse(proto.is_dance_combo(FakeJoy(lt=-1.0, rt=-1.0)))
        self.assertFalse(proto.is_dance_combo(FakeJoy(lt=-1.0, dpad_vertical=1.0)))
        self.assertFalse(proto.is_dance_combo(FakeJoy(rt=-1.0, dpad_vertical=1.0)))

    def test_rejects_extra_keys(self):
        for name in ("a", "b", "x", "y", "lb", "rb", "back", "start", "center"):
            self.assertFalse(
                proto.is_dance_combo(combo_joy(**{name: 1.0})), name
            )

    def test_rejects_wrong_dpad_direction(self):
        self.assertFalse(proto.is_dance_combo(combo_joy(dpad_vertical=-1.0)))
        self.assertFalse(proto.is_dance_combo(combo_joy(dpad_horizontal=1.0)))

    def test_ignores_sticks(self):
        self.assertTrue(
            proto.is_dance_combo(combo_joy(l_vertical=0.7, r_horizontal=-0.4))
        )


class ComboDetectorTest(unittest.TestCase):
    def test_fires_once_per_press(self):
        detector = ComboDetector(debounce_s=0.08, min_interval_s=0.0)
        self.assertEqual(detector.update(False, 0.0), None)
        self.assertEqual(detector.update(True, 0.10), "ok")
        for step in range(1, 20):  # 按住 2s，只触发一次
            self.assertIsNone(detector.update(True, 0.10 + step * 0.1))
        self.assertEqual(detector.fired, 1)

    def test_rearm_after_release(self):
        detector = ComboDetector(debounce_s=0.08)
        detector.update(True, 0.10)
        detector.update(False, 0.20)  # 松开任意键
        self.assertEqual(detector.update(True, 0.30), "ok")
        self.assertEqual(detector.fired, 2)

    def test_debounce_drops_edges_too_close(self):
        detector = ComboDetector(debounce_s=0.2, min_interval_s=0.0)
        self.assertEqual(detector.update(True, 1.0), "ok")
        detector.update(False, 1.02)
        self.assertEqual(detector.update(True, 1.05), "debounced")
        detector.update(False, 1.10)
        self.assertEqual(detector.update(True, 1.30), "ok")
        self.assertEqual(detector.fired, 2)
        self.assertEqual(detector.debounced, 1)

    def test_min_interval_limits_repeat(self):
        detector = ComboDetector(debounce_s=0.0, min_interval_s=1.5)
        self.assertEqual(detector.update(True, 10.0), "ok")
        detector.update(False, 10.3)
        self.assertEqual(detector.update(True, 10.5), "rate_limited")
        detector.update(False, 10.6)
        self.assertEqual(detector.update(True, 11.6), "ok")
        self.assertEqual(detector.rate_limited, 1)

    def test_edge_detect_before_debounce(self):
        """持续按住期间不会因为去抖窗口结束而再次触发。"""
        detector = ComboDetector(debounce_s=0.05)
        detector.update(True, 5.0)
        for step in range(1, 10):
            self.assertIsNone(detector.update(True, 5.0 + step * 0.5))
        self.assertEqual(detector.fired, 1)


class RawJoyAdapterTest(unittest.TestCase):
    def make(self, lt=-1.0, rt=-1.0, dpad=1.0):
        axes = [0.0] * 8
        axes[2] = lt
        axes[5] = rt
        axes[7] = dpad

        class Msg(object):
            pass

        msg = Msg()
        msg.axes = axes
        msg.buttons = [0] * 11
        return msg

    def test_combo(self):
        adapter = RawJoyAdapter()
        self.assertTrue(adapter.combo_active(self.make()))
        self.assertFalse(adapter.combo_active(self.make(dpad=0.0)))
        self.assertFalse(adapter.combo_active(self.make(lt=0.0)))

    def test_short_axes_do_not_raise(self):
        adapter = RawJoyAdapter()

        class Msg(object):
            axes = [0.0]

        self.assertFalse(adapter.combo_active(Msg()))


class TestDanceEndSignal(unittest.TestCase):
    """舞毕判定：以厂商 /sim2real_state_info 状态切换为准（docs/dance1.md §10）。"""

    VENDOR = "byd_bb"

    # 2026-12-01 11:32 日志里的真实开场序列
    START = [
        (10, "running", "amp"),
        (11, "running", "lr"),
        (12, "pre policy change", "lr"),
        (13, "running", "byd_bb"),
    ]

    def test_not_finished_while_dancing(self):
        self.assertIsNone(
            proto.dance_end_signal(self.START, 10, self.VENDOR)
        )

    def test_post_policy_change_ends(self):
        entries = self.START + [(14, "post policy change", "byd_bb")]
        self.assertEqual(
            proto.dance_end_signal(entries, 10, self.VENDOR),
            "post_policy_change",
        )

    def test_policy_switch_back_ends(self):
        entries = self.START + [(14, "running", "amp")]
        self.assertEqual(
            proto.dance_end_signal(entries, 10, self.VENDOR), "policy_back:amp"
        )

    def test_stale_message_before_baseline_is_ignored(self):
        entries = [(5, "post policy change", "byd_bb")] + self.START
        self.assertIsNone(proto.dance_end_signal(entries, 10, self.VENDOR))

    def test_no_state_info(self):
        self.assertIsNone(proto.dance_end_signal([], 0, self.VENDOR))

    def test_fallback_without_policy_name(self):
        entries = [(20, "traj series", ""), (21, "running", "")]
        self.assertEqual(
            proto.dance_end_signal(entries, 19, self.VENDOR),
            "back_to_walk:running",
        )

    def test_standing_is_walk_state(self):
        # 动作前后都可能是 standing，不能把它当"动作开始"
        entries = [(20, "standing", ""), (21, "standing", "")]
        self.assertIsNone(proto.dance_end_signal(entries, 19, self.VENDOR))


if __name__ == "__main__":
    unittest.main()
