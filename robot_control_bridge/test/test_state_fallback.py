#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""control_protocol.fsm_fallback_state 单元测试。

背景：Mini Pi 没有 /sim2real_state_info，运行态只能靠 /fsm_state；
fsm 5/6/7 才允许当 running 放行 move，其余一律拒绝（fail-closed）。
这里锁定兜底规则，防止哪天被"顺手放宽"成危险值。
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import control_protocol as proto


class FsmFallbackTest(unittest.TestCase):
    def test_exec_modes_map_to_running(self):
        for code in (5, 6, 7):
            self.assertEqual(
                proto.fsm_fallback_state(code, age_s=0.1, timeout_s=3.0), "running"
            )

    def test_shutdown_and_candidate_modes_do_not_fallback(self):
        # 保护停机 / 模式选择 / 标定 / 示教 / 开发：一律不兜底，宁可拒绝
        for code in (0, 1, 2, 3, 4, 8, 9, 10, 11, 12, 13, 14, 15, 16):
            self.assertIsNone(
                proto.fsm_fallback_state(code, age_s=0.1, timeout_s=3.0),
                "fsm=%d 不应该兜底成 running" % code,
            )

    def test_stale_fsm_does_not_fallback(self):
        self.assertIsNone(proto.fsm_fallback_state(5, age_s=10.0, timeout_s=3.0))

    def test_missing_fsm_does_not_fallback(self):
        self.assertIsNone(proto.fsm_fallback_state(None, age_s=0.1, timeout_s=3.0))
        self.assertIsNone(proto.fsm_fallback_state(5, age_s=None, timeout_s=3.0))

    def test_disabled_does_not_fallback(self):
        self.assertIsNone(
            proto.fsm_fallback_state(5, age_s=0.1, timeout_s=3.0, enabled=False)
        )

    def test_garbage_value_does_not_raise(self):
        self.assertIsNone(proto.fsm_fallback_state("nope", age_s=0.1, timeout_s=3.0))

    def test_fsm_state_name(self):
        self.assertEqual(proto.fsm_state_name(5), "EXEC_DEFAULT")
        self.assertEqual(proto.fsm_state_name(8), "PROTECTION_SHUTDOWN")
        self.assertIsNone(proto.fsm_state_name(None))


if __name__ == "__main__":
    unittest.main()