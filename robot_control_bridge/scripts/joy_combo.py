#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""手柄组合键检测（纯逻辑，不依赖 ROS / MQTT，便于单测）。

规则来自需求 6.4：
  - LT、RT、十字键上 三键同时按下，且十字键上出现"上升沿"才算一次触发；
  - 按住只触发一次；松开任意一键后重新满足条件才会再次触发；
  - 先做边沿检测，再做去抖（debounce_ms，建议 50~100ms），
    并可选最小触发间隔（min_interval_ms），防止抖动造成连续动作。
"""


class ComboDetector(object):
    """组合键上升沿 → 去抖 → 单次触发。"""

    def __init__(self, debounce_s=0.08, min_interval_s=0.0):
        self.debounce_s = max(0.0, float(debounce_s))
        self.min_interval_s = max(0.0, float(min_interval_s))
        self.prev_active = False
        self.armed = True
        self.last_fire = None
        self.fired = 0
        self.debounced = 0
        self.rate_limited = 0

    def update(self, active, now):
        """喂入一帧组合键状态。

        返回：
          "ok"           —— 本次算一次合法触发，调用方应执行动作
          "debounced"    —— 检测到上升沿，但距上次触发不足 debounce，丢弃
          "rate_limited" —— 距上次触发不足 min_interval，丢弃
          None           —— 没有上升沿（按住 / 未按下）
        """
        active = bool(active)
        verdict = None
        if active and not self.prev_active:
            # 1) 边沿检测：只在 combo 由假变真的那一帧处理
            if not self.armed:  # 防御：正常不会走到
                self.prev_active = active
                return None
            if self.last_fire is not None and now - self.last_fire < self.debounce_s:
                verdict = "debounced"
                self.debounced += 1
            elif (
                self.min_interval_s > 0.0
                and self.last_fire is not None
                and now - self.last_fire < self.min_interval_s
            ):
                verdict = "rate_limited"
                self.rate_limited += 1
            else:
                # 2) 去抖通过：消费本次按下，按住期间不再触发
                self.armed = False
                self.last_fire = now
                self.fired += 1
                verdict = "ok"
        elif not active:
            # 松开任意一键 -> 重新武装
            self.armed = True
        self.prev_active = active
        return verdict

    def reset(self):
        self.prev_active = False
        self.armed = True
        self.last_fire = None

    def stats(self):
        return {
            "fired": self.fired,
            "debounced": self.debounced,
            "rate_limited": self.rate_limited,
            "armed": self.armed,
            "held": self.prev_active,
        }


class RawJoyAdapter(object):
    """sensor_msgs/Joy（原始 /joy）-> 与厂商等价的组合键布尔值。

    现场 joy_teleop 把 axis 2/5/7 原样（scale=1.0, offset=0.0）映射到
    sim2real_msg/Joy 的 lt/rt/dpad_vertical，所以原始 /joy 上的判定阈值
    与映射后完全一致：lt/rt < -0.5，十字键上 == +1.0。
    """

    def __init__(
        self,
        lt_index=2,
        rt_index=5,
        dpad_up_index=7,
        pressed_threshold=0.5,
        dpad_up_value=1.0,
        dpad_eps=0.1,
    ):
        self.lt_index = int(lt_index)
        self.rt_index = int(rt_index)
        self.dpad_up_index = int(dpad_up_index)
        self.pressed_threshold = float(pressed_threshold)
        self.dpad_up_value = float(dpad_up_value)
        self.dpad_eps = float(dpad_eps)

    def _axis(self, message, index):
        try:
            return float(message.axes[index])
        except (IndexError, AttributeError, TypeError):
            return 0.0

    def combo_active(self, message):
        lt = self._axis(message, self.lt_index)
        rt = self._axis(message, self.rt_index)
        dpad = self._axis(message, self.dpad_up_index)
        return (
            lt < -self.pressed_threshold
            and rt < -self.pressed_threshold
            and abs(dpad - self.dpad_up_value) <= self.dpad_eps
        )