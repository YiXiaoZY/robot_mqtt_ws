#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cmd_vel_mux：/cmd_vel 与 /joy_msg 的唯一写入者。

仲裁规则：
  - web（控制桥）最近 500ms 内有消息 -> web 优先，手柄消息丢弃
  - 否则手柄优先；web 交还时若其最后指令是静止（跳舞/急停/待机），手柄立即接管，
    若 web 正在运动，则手柄必须回中 300ms 才恢复，防止跳变
  - 任何输入静默 >500ms -> 以 20Hz 输出零速（安全兜底）
  - 启动/收到 web 指令时通过 ROS master 校验没有第三方发布者

注意：output_enabled=false（默认）时只发 dry-run 话题，绝不碰真实运动话题。
"""

import os
import sys
import threading
import time

# 保证导入的是本目录下的 control_protocol：catkin 生成的 devel/lib/<pkg>/*.py
# 是 relay 包装（exec 到独立 dict），被 import 时会变成空模块。
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rospy
import rosgraph
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from sim2real_msg.msg import Joy

import control_protocol as proto

BUTTONS = (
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
)
AXES = (
    "l_horizontal",
    "l_vertical",
    "r_horizontal",
    "r_vertical",
    "dpad_horizontal",
    "dpad_vertical",
)


def twist_neutral(message):
    return (
        abs(message.linear.x) < 0.05
        and abs(message.linear.y) < 0.05
        and abs(message.angular.z) < 0.05
    )


def joy_neutral(message):
    if message.lt < -0.5 or message.rt < -0.5:
        return False
    for name in BUTTONS:
        if abs(getattr(message, name)) > 0.5:
            return False
    for name in AXES:
        if abs(getattr(message, name)) > 0.2:
            return False
    return True


class CmdVelMux(object):
    def __init__(self):
        self.output_enabled = bool(rospy.get_param("~output_enabled", False))
        self.web_hold = float(rospy.get_param("~web_hold_s", 0.5))
        self.input_timeout = float(rospy.get_param("~input_timeout_s", 0.5))
        self.rearm_s = float(rospy.get_param("~rearm_neutral_s", 0.3))

        # 动作组合键唯一触发源：控制桥活着时，丢掉手柄直接送来的 lt+rt+dpu 帧，
        # 由控制桥检测组合键并统一注入，保证"平台按钮 + 手柄组合键"只触发一次。
        # 桥没有心跳（>bridge_timeout_s）时自动失效，手柄恢复厂商原生触发。
        self.suppress_action_combo = bool(
            rospy.get_param("~suppress_action_combo", True)
        )
        self.bridge_status_topic = rospy.get_param(
            "~bridge_status_topic", "/control_bridge/status"
        )
        self.bridge_timeout = float(rospy.get_param("~bridge_timeout_s", 3.0))
        self.bridge_alive_at = 0.0
        self.last_combo_log = 0.0

        self.in_cmd_teleop = rospy.get_param("~inputs/cmd_vel_teleop", "/cmd_vel_teleop")
        self.in_joy_teleop = rospy.get_param("~inputs/joy_msg_teleop", "/joy_msg_teleop")
        self.in_cmd_web = rospy.get_param("~inputs/cmd_vel_web", "/cmd_vel_web")
        self.in_joy_web = rospy.get_param("~inputs/joy_msg_web", "/joy_msg_web")

        if self.output_enabled:
            self.out_cmd = rospy.get_param("~outputs/cmd_vel", "/cmd_vel")
            self.out_joy = rospy.get_param("~outputs/joy_msg", "/joy_msg")
        else:
            self.out_cmd = rospy.get_param(
                "~outputs/cmd_vel_dry", "/cmd_vel_mux_dryrun"
            )
            self.out_joy = rospy.get_param(
                "~outputs/joy_msg_dry", "/joy_msg_mux_dryrun"
            )

        self.lock = threading.Lock()
        now = time.monotonic()
        self.last_web = now
        self.last_teleop = now
        self.mode_web = False
        self.cmd_armed = False
        self.joy_armed = False
        self.cmd_neutral_since = None
        self.joy_neutral_since = None
        # web 最近一条速度/摇杆指令，用于判断交还控制时机器人是否本来就在静止
        self.last_web_twist = None
        self.last_web_joy_neutral = True
        self.conflict = False
        self.last_conflict_log = 0.0
        self.last_writer_check = 0.0
        self.last_safety_log = 0.0

        self.cmd_pub = rospy.Publisher(self.out_cmd, Twist, queue_size=10)
        self.joy_pub = rospy.Publisher(self.out_joy, Joy, queue_size=10)

        rospy.Subscriber(
            self.in_cmd_teleop, Twist, self._on_teleop_cmd, queue_size=10
        )
        rospy.Subscriber(self.in_joy_teleop, Joy, self._on_teleop_joy, queue_size=10)
        rospy.Subscriber(self.in_cmd_web, Twist, self._on_web_cmd, queue_size=10)
        rospy.Subscriber(self.in_joy_web, Joy, self._on_web_joy, queue_size=10)
        if self.suppress_action_combo:
            rospy.Subscriber(
                self.bridge_status_topic, String, self._on_bridge_status, queue_size=1
            )

        self.timer = rospy.Timer(rospy.Duration(0.05), self._tick)
        rospy.on_shutdown(self._shutdown)

        rospy.loginfo(
            "cmd_vel_mux: output_enabled=%s out=(%s, %s) web_hold=%.2fs",
            self.output_enabled,
            self.out_cmd,
            self.out_joy,
            self.web_hold,
        )
        if self.output_enabled:
            rospy.Timer(
                rospy.Duration(1.0), lambda _evt: self._check_single_writer()
            )
            threading.Timer(1.0, self._check_single_writer).start()

    # ------------------------------------------------------------- writers
    def _publish_cmd(self, message):
        self.cmd_pub.publish(message)

    def _publish_joy(self, message):
        self.joy_pub.publish(message)

    def _zero_cmd(self):
        message = Twist()
        message.linear.z = 1.0
        self._publish_cmd(message)

    # -------------------------------------------------------------- inputs
    def _on_bridge_status(self, _message):
        """控制桥心跳（/control_bridge/status，2s 一次）。"""
        self.bridge_alive_at = time.monotonic()

    def _bridge_alive(self, now=None):
        if not self.suppress_action_combo:
            return False
        if now is None:
            now = time.monotonic()
        return (now - self.bridge_alive_at) <= self.bridge_timeout

    def _on_web_cmd(self, message):
        self.last_web_twist = (
            message.linear.x,
            message.linear.y,
            message.angular.z,
        )
        self._on_web()
        if self.conflict:
            return
        self._publish_cmd(message)

    def _on_web_joy(self, message):
        self.last_web_joy_neutral = joy_neutral(message)
        self._on_web()
        if self.conflict:
            return
        self._publish_joy(message)

    def _on_web(self):
        now = time.monotonic()
        with self.lock:
            if not self.mode_web:
                rospy.loginfo("cmd_vel_mux: web control takes over")
            self.mode_web = True
            self.last_web = now
            self.cmd_armed = False
            self.joy_armed = False
            self.cmd_neutral_since = None
            self.joy_neutral_since = None
        if self.output_enabled and not self.conflict:
            if now - self.last_writer_check > 2.0:
                self.last_writer_check = now
                self._check_single_writer()

    def _web_was_idle(self):
        """web 最后一条速度指令是否静止（跳舞、急停、待机都是这种情况）。"""
        if self.last_web_twist is None:
            return True
        x, y, z = self.last_web_twist
        return abs(x) < 0.05 and abs(y) < 0.05 and abs(z) < 0.05

    def _on_teleop_cmd(self, message):
        now = time.monotonic()
        with self.lock:
            self.last_teleop = now
            if self.mode_web:
                return
            if not self.cmd_armed:
                if twist_neutral(message):
                    if self.cmd_neutral_since is None:
                        self.cmd_neutral_since = now
                    elif now - self.cmd_neutral_since >= self.rearm_s:
                        self.cmd_armed = True
                        rospy.loginfo("cmd_vel_mux: teleop cmd_vel re-armed")
                    else:
                        return
                else:
                    self.cmd_neutral_since = None
                    return
        self._publish_cmd(message)

    def _on_teleop_joy(self, message):
        now = time.monotonic()
        if self._bridge_alive(now) and proto.is_dance_combo(message):
            # 该组合键由控制桥统一触发（桥内 detect -> run_action -> /joy_msg_web），
            # 这里丢弃原帧，避免厂商同时收到两份而执行两次。
            with self.lock:
                self.last_teleop = now
            if now - self.last_combo_log > 2.0:
                self.last_combo_log = now
                rospy.loginfo(
                    "cmd_vel_mux: suppressed teleop lt+rt+dpu "
                    "(owned by control_bridge)"
                )
            return
        with self.lock:
            self.last_teleop = now
            if self.mode_web:
                return
            if not self.joy_armed:
                if joy_neutral(message):
                    if self.joy_neutral_since is None:
                        self.joy_neutral_since = now
                    elif now - self.joy_neutral_since >= self.rearm_s:
                        self.joy_armed = True
                        rospy.loginfo("cmd_vel_mux: teleop joy_msg re-armed")
                    else:
                        return
                else:
                    self.joy_neutral_since = None
                    return
        self._publish_joy(message)

    # ---------------------------------------------------------------- tick
    def _tick(self, _event):
        now = time.monotonic()
        with self.lock:
            was_web = self.mode_web
            if was_web and now - self.last_web > self.web_hold:
                self.mode_web = False
                # 交还时机：web 最后一条速度指令若是静止（跳舞/急停/待机正是如此），
                # 说明机器人本来就不动，手柄不必再等回中窗口，直接放行。
                # 手柄流是事件驱动的（joy_node autorepeat_rate=0，只在摇杆变化时发），
                # 若用户已经把杆推出去，就再也凑不出"连续 0.3s neutral"，
                # 会表现为舞毕后长时间推杆不动（实测 47s）。
                idle = self._web_was_idle()
                self.cmd_armed = idle
                self.joy_armed = idle and self.last_web_joy_neutral
                self.cmd_neutral_since = None
                self.joy_neutral_since = None
                rospy.loginfo(
                    "cmd_vel_mux: web control idle, back to teleop (%s)",
                    "armed immediately, web was commanding zero"
                    if idle
                    else "waiting for neutral re-arm, web was moving",
                )
                handover = True
            else:
                handover = False
            silent = (
                now - self.last_web > self.input_timeout
                and now - self.last_teleop > self.input_timeout
            )
        if handover:
            self._zero_cmd()
        # 防御：conflict 一旦置位，必须能自愈（不依赖 web 流量触发）
        if self.output_enabled:
            with self.lock:
                due = now - self.last_writer_check > 5.0
                if due:
                    self.last_writer_check = now
            if due:
                self._check_single_writer()
        if silent and not self.mode_web:
            self._zero_cmd()
            if now - self.last_safety_log > 2.0:
                rospy.logwarn(
                    "cmd_vel_mux: no teleop/web input for %.1fs, holding zero",
                    now - max(self.last_web, self.last_teleop),
                )
                self.last_safety_log = now

    # ------------------------------------------------------- safety checks
    def _publishers(self, topic):
        try:
            master = rosgraph.Master("/cmd_vel_mux")
            state = master.getSystemState()
        except Exception:
            return []
        for name, nodes in state[0]:
            if name == topic:
                return list(nodes)
        return []

    def _check_single_writer(self):
        if not self.output_enabled:
            return
        me = rospy.get_name()
        foreign = []
        for topic in (self.out_cmd, self.out_joy):
            for node in self._publishers(topic):
                if node != me:
                    foreign.append((topic, node))
        if foreign:
            if not self.conflict:
                rospy.logerr(
                    "cmd_vel_mux: single-writer violation %s; web control disabled",
                    foreign,
                )
            self.conflict = True
            self.last_conflict_log = time.monotonic()
        else:
            if self.conflict:
                rospy.logwarn("cmd_vel_mux: single-writer restored")
            self.conflict = False

    def _shutdown(self):
        self.timer.shutdown()
        try:
            if self.output_enabled:
                self._zero_cmd()
        except Exception:
            pass
        rospy.loginfo("cmd_vel_mux: stopped")


def main():
    rospy.init_node("cmd_vel_mux")
    CmdVelMux()
    rospy.spin()


if __name__ == "__main__":
    main()
