#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""WonderMeet 机器人侧控制桥（wondermeet.control.v1，Mini Pi 版）。

职责：
  - 只订阅 <prefix>/<device>/control（QoS1），绝不向控制话题发布
  - 验签 -> 字段校验 -> 会话/序号/TTL -> 执行
  - move: 转成 /cmd_vel_web（由 cmd_vel_mux 仲裁后写 /cmd_vel）
  - state: 零速后向 /joy_msg_web 注入厂商组合键脉冲（站立/解锁/锁定/蹲下）
  - stop: 回调线程内立即置停；独立线程 20Hz 输出零速（800ms 看门狗）

Mini Pi 适配（2026-12-04）：
  - 底座只发布 /fsm_state，没有 /sim2real_state_info，也没有动作库；
    因此不做动作（dance-1）、不做群控、不做“姿态动作完成后校验”。
  - 四个姿态动作按厂商语义发脉冲即算完成：站立=start×1、蹲下=rb×1、
    解锁/锁定=lb×2（厂商 lb 用沿检测，两条恰好切换一次）。
  - move 的门控仍要求 /fsm_state 报 EXEC_*（即 running），这是 Mini Pi 上
    唯一能判断“策略在跑”的信号；信号缺失时 fail-closed。
"""

import json
import os
import queue
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rospy
import paho.mqtt.client as mqtt
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Int32

from sim2real_msg.msg import Joy

import control_protocol as proto


def load_token():
    """与遥测桥共用同一 token；环境变量优先，其次 token_file。"""
    token = os.environ.get("WONDERMEET_BRIDGE_TOKEN", "").strip()
    if not token:
        token_path = rospy.get_param("~token_file", "").strip()
        if not token_path:
            token_path = "~/.config/wondermeet/bridge_token"
        token_path = os.path.expanduser(token_path)
        try:
            with open(token_path, "r", encoding="utf-8") as token_file:
                token = token_file.readline().rstrip("\r\n")
        except OSError as exc:
            raise RuntimeError("cannot read token file %s: %s" % (token_path, exc))
    if len(token) < 32:
        raise RuntimeError("HMAC token must contain at least 32 characters")
    return token


class RateLimitedLog(object):
    """拒绝类日志限频，避免坏报文刷屏。"""

    def __init__(self, interval=1.0):
        self.interval = interval
        self.last = 0.0
        self.suppressed = 0

    def _emit(self, level, message, *args):
        now = time.monotonic()
        if now - self.last >= self.interval:
            if self.suppressed:
                message = message + " (suppressed %d similar)" % self.suppressed
                self.suppressed = 0
            level(message, *args)
            self.last = now
        else:
            self.suppressed += 1

    def warn(self, message, *args):
        self._emit(rospy.logwarn, message, *args)

    def info(self, message, *args):
        self._emit(rospy.loginfo, message, *args)


class ControlBridge(object):
    def __init__(self):
        self.dry_run = bool(rospy.get_param("~dry_run", True))

        self.device_number = rospy.get_param("~device_number", "HT-001")
        self.brand = rospy.get_param("~brand", proto.BRAND)
        self.model = rospy.get_param("~model", "Mini Pi")
        self.schema = rospy.get_param("~schema", proto.SCHEMA)

        self.topic_prefix = rospy.get_param(
            "~topic_prefix", "wondermeet/robot"
        ).rstrip("/")
        self.control_topic = "{}/{}/control".format(
            self.topic_prefix, self.device_number
        )

        self.mqtt_host = rospy.get_param("~mqtt/host", "192.168.1.128")
        self.mqtt_port = int(rospy.get_param("~mqtt/port", 1883))
        self.mqtt_keepalive = int(rospy.get_param("~mqtt/keepalive", 30))
        self.mqtt_tls = bool(rospy.get_param("~mqtt/tls", False))
        self.mqtt_ca = rospy.get_param("~mqtt/tls_ca", "")
        self.mqtt_user_env = rospy.get_param(
            "~mqtt/username_env", "WONDERMEET_MQTT_USERNAME"
        )
        self.mqtt_pass_env = rospy.get_param(
            "~mqtt/password_env", "WONDERMEET_MQTT_PASSWORD"
        )

        self.speeds = {
            "forward": float(rospy.get_param("~speeds/forward", 0.35)),
            "backward": float(rospy.get_param("~speeds/backward", 0.35)),
            "strafe": float(rospy.get_param("~speeds/strafe", 0.45)),
            "turn": float(rospy.get_param("~speeds/turn", 1.20)),
        }
        self.boost_z = float(rospy.get_param("~speeds/boost_z", 1.0))

        self.move_ttl = float(rospy.get_param("~timeouts/move_ttl_ms", 800)) / 1000.0
        self.state_ttl = (
            float(rospy.get_param("~timeouts/state_ttl_ms", 30000)) / 1000.0
        )
        self.stop_ttl = (
            float(rospy.get_param("~timeouts/stop_ttl_ms", 5000)) / 1000.0
        )
        self.session_idle = float(rospy.get_param("~timeouts/session_idle_s", 3.0))
        self.publish_hz = float(rospy.get_param("~timeouts/publish_hz", 20.0))
        self.clock_skew_warn = float(
            rospy.get_param("~timeouts/clock_skew_warn_s", 1.0)
        )
        self.stop_hold = 0.2

        # ---- 姿态脉冲参数（站立/解锁/锁定/蹲下）----
        self.pulse_period = float(rospy.get_param("~states/pulse_period_s", 0.06))
        self.zero_hold = float(rospy.get_param("~states/zero_hold_s", 0.25))
        # 发完脉冲后的收尾静默：不阻塞指令流，只是让状态机转完再接受下一条 move
        self.state_settle = float(rospy.get_param("~states/settle_s", 0.6))

        self.status_heartbeat = float(rospy.get_param("~status/heartbeat_s", 2.0))

        # Mini Pi 只有 /fsm_state（20Hz 重复发布），用它兜底行为状态
        self.fsm_topic = rospy.get_param("~fsm_topic", "/fsm_state")
        self.state_fsm_fallback = bool(rospy.get_param("~state/fsm_fallback", True))
        self.state_fsm_timeout = float(rospy.get_param("~state/fsm_timeout_s", 3.0))

        self.control_topic_pub = rospy.get_param(
            "~topics/cmd_vel_web", "/cmd_vel_web"
        )
        self.joy_topic_pub = rospy.get_param("~topics/joy_msg_web", "/joy_msg_web")

        self.secret = load_token().encode("utf-8")
        self.log_reject = RateLimitedLog(1.0)
        self.log_move = RateLimitedLog(1.0)
        self.log_clock = RateLimitedLog(5.0)
        self.log_state_source = RateLimitedLog(60.0)
        self.reject_count = 0

        self.lock = threading.RLock()
        self.state_lock = threading.Lock()
        self.fsm_code = None
        self.fsm_at = 0.0

        self.active = False
        self.last_activity = 0.0
        self.session_id = None
        self.last_seq = -1
        self.twist = (0.0, 0.0, 0.0)
        self.cmd_deadline = 0.0
        self.halt_until = 0.0
        self.state_busy = False
        self.abort_state = False
        self.state_serial = 0
        self.stop_serial = 0
        self.session_end_at = 0.0
        self.last_state_cmd = None
        self.last_state_at = 0.0

        self.last_stop_issued_at = None
        self.last_stop_at = 0.0
        self.motion_state = "idle"

        self.queue = queue.Queue(maxsize=4)
        self.stop_event = threading.Event()

        self.mqtt_connected = False
        self.status_seq = 0
        self.last_status = ""
        self.last_status_at = 0.0
        self.shutdown_started = False

        # ---- ROS ----
        self.cmd_pub = rospy.Publisher(
            self.control_topic_pub, Twist, queue_size=1
        )
        self.joy_pub = rospy.Publisher(
            self.joy_topic_pub, Joy, queue_size=4
        )
        self.status_pub = rospy.Publisher(
            "/control_bridge/status", String, queue_size=1, latch=True
        )
        rospy.Subscriber(self.fsm_topic, Int32, self._on_fsm, queue_size=1)

        self.motion_thread = threading.Thread(
            target=self._motion_loop, name="motion-watchdog"
        )
        self.motion_thread.daemon = True
        self.worker_thread = threading.Thread(
            target=self._worker_loop, name="command-worker"
        )
        self.worker_thread.daemon = True

        self.mqtt_client = self._build_mqtt_client()

        rospy.loginfo(
            "control bridge: device=%s model=%s topic=%s dry_run=%s",
            self.device_number,
            self.model,
            self.control_topic,
            self.dry_run,
        )

    # ------------------------------------------------------------------ MQTT
    def _build_mqtt_client(self):
        client = mqtt.Client(
            client_id="{}-control{}".format(
                self.device_number, "-dryrun" if self.dry_run else ""
            ),
            clean_session=True,
        )
        username = os.environ.get(self.mqtt_user_env, "").strip()
        password = os.environ.get(self.mqtt_pass_env, "").strip()
        if username:
            client.username_pw_set(username, password or None)
        if self.mqtt_tls:
            client.tls_set(ca_certs=self.mqtt_ca or None)

        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        client.reconnect_delay_set(min_delay=1, max_delay=10)
        return client

    def _on_connect(self, client, userdata, flags, rc):
        if rc != 0:
            rospy.logerr("control bridge: MQTT connect failed rc=%s", rc)
            return
        self.mqtt_connected = True
        result, _mid = client.subscribe(self.control_topic, qos=1)
        if result != mqtt.MQTT_ERR_SUCCESS:
            rospy.logerr(
                "control bridge: subscribe %s failed rc=%s", self.control_topic, result
            )
        else:
            rospy.loginfo(
                "control bridge: subscribed %s (QoS1)", self.control_topic
            )
        self._publish_status(force=True)

    def _on_disconnect(self, client, userdata, rc):
        self.mqtt_connected = False
        if rc != 0:
            rospy.logwarn(
                "control bridge: [%s] MQTT disconnected rc=%s, will retry; "
                "zero velocity now",
                self.device_number,
                rc,
            )
        # 断连立即零速，不等重连、不等下一条消息
        self._force_halt()
        self._publish_status(force=True)

    def _force_halt(self, hold=None):
        """立即输出零速并保持一小段；用于 MQTT 断连等异常路径。"""
        hold = self.stop_hold if hold is None else hold
        now = time.monotonic()
        with self.lock:
            self.active = True
            self.last_activity = now
            self.twist = (0.0, 0.0, 0.0)
            self.cmd_deadline = 0.0
            self.halt_until = now + hold
            self.session_end_at = now + hold + 0.6
            self.motion_state = "idle"

    def _on_message(self, client, userdata, message):
        if message.topic != self.control_topic:
            return
        try:
            self._handle_raw(message.payload)
        except Exception as exc:  # 防御：任何异常都不能打挂 paho 线程
            rospy.logerr("control bridge: unhandled error: %s", exc)

    # ------------------------------------------------------------- protocol
    def _handle_raw(self, raw):
        try:
            inner, _payload = proto.verify_envelope(raw, self.secret)
        except proto.ProtocolError as exc:
            self.reject_count += 1
            if exc.code == "bad_signature":
                self.log_reject.warn(
                    "control bridge: [%s] dropped message (bad signature), total=%d",
                    self.device_number,
                    self.reject_count,
                )
            else:
                self.log_reject.warn(
                    "control bridge: [%s] dropped message (%s: %s)",
                    self.device_number,
                    exc.code,
                    exc.message,
                )
            return

        try:
            command = proto.validate_command(
                inner, self.device_number, self.brand, self.model, self.schema
            )
        except proto.ProtocolError as exc:
            self.reject_count += 1
            self.log_reject.warn(
                "control bridge: [%s] invalid command (%s: %s)",
                self.device_number,
                exc.code,
                exc.message,
            )
            return

        self._check_clock_skew(command)

        if command["action"] == proto.ACTION_STOP:
            self._handle_stop(command)
        elif command["action"] == proto.ACTION_MOVE:
            self._handle_move(command)
        else:
            self._enqueue_state(command)

    def _check_clock_skew(self, command):
        skew = time.time() - command["issued_at"].timestamp()
        if abs(skew) > self.clock_skew_warn:
            self.log_clock.warn(
                "control bridge: clock skew %.3fs (issued_at=%s); check NTP",
                skew,
                command["issued_at"].isoformat(),
            )

    def _accept_session(self, command):
        """move/state 的会话与序号过滤；返回 False 表示应丢弃。"""
        with self.lock:
            if command["session_id"] != self.session_id:
                self.session_id = command["session_id"]
                self.last_seq = -1
                rospy.loginfo(
                    "control bridge: new session %s",
                    proto.mask_session(command["session_id"]),
                )
            if command["sequence"] <= self.last_seq:
                return False
            self.last_seq = command["sequence"]
            return True

    # ------------------------------------------------------------------ stop
    def _handle_stop(self, command):
        now = time.monotonic()
        with self.lock:
            self.stop_serial += 1
            self.state_serial += 1  # 使正在执行的姿态脉冲立即失效
            self.active = True
            self.last_activity = now
            self.twist = (0.0, 0.0, 0.0)
            self.cmd_deadline = 0.0
            self.halt_until = now + self.stop_hold
            self.abort_state = True
            self.session_end_at = now + self.stop_hold + 0.6
            # stop 无条件优先：记录签发时刻，后续早于它的旧 move 一律丢弃
            self.last_stop_at = now
            self.last_stop_issued_at = command["issued_at"]
            self.motion_state = "stopping"
        dropped = 0
        while True:
            try:
                self.queue.get_nowait()
                dropped += 1
            except queue.Empty:
                break
        if dropped:
            rospy.logwarn(
                "control bridge: STOP dropped %d pending state cmd(s)", dropped
            )
        rospy.logwarn(
            "control bridge: [%s] STOP session=%s seq=%s (priority, TTL/seq ignored)",
            self.device_number,
            proto.mask_session(command["session_id"]),
            command["sequence"],
        )
        self._publish_status(force=True)

    # ------------------------------------------------------------------ move
    def _handle_move(self, command):
        if self.state_busy:
            # 姿态动作（起立/蹲下/开关使能）期间不接受运动指令
            self.log_move.warn(
                "control bridge: [%s] move seq=%s ignored while state=%s is running",
                self.device_number,
                command["sequence"],
                self.last_state_cmd,
            )
            return
        if not self._accept_session(command):
            self.log_move.warn(
                "control bridge: [%s] stale move seq=%s (last=%s) dropped",
                self.device_number,
                command["sequence"],
                self.last_seq,
            )
            return

        direction = command["direction"]
        reason, remaining = proto.evaluate_move(
            command, self.move_ttl, self.last_stop_issued_at
        )
        if reason == "expired":
            self.log_reject.warn(
                "control bridge: [%s] expired move seq=%s (expires_at=%s) dropped",
                self.device_number,
                command["sequence"],
                command["expires_at"].isoformat(),
            )
            return
        if reason == "after_stop":
            # 松开后到达的旧 move：签发时间不晚于最近一次 stop，必须丢弃
            self.log_reject.warn(
                "control bridge: [%s] late move seq=%s issued_at=%s <= stop %s dropped",
                self.device_number,
                command["sequence"],
                command["issued_at"].isoformat(),
                self.last_stop_issued_at.isoformat(),
            )
            return

        state = self._current_state()
        if state != "running":
            self.log_reject.warn(
                "control bridge: [%s] %s ignored, robot state=%r (need running)",
                self.device_number,
                direction,
                state,
            )
            return

        x, y, wz = proto.direction_to_twist(direction, self.speeds)
        now = time.monotonic()
        with self.lock:
            self.twist = (x, y, wz)
            self.cmd_deadline = now + remaining
            self.session_end_at = 0.0
            self.active = True
            self.last_activity = now
            if direction == "turn_left":
                self.motion_state = "turning_left"
            elif direction == "turn_right":
                self.motion_state = "turning_right"
            else:
                self.motion_state = "moving"
        self.log_move.info(
            "control bridge: [%s] move %s seq=%s vx=%.2f vy=%.2f wz=%.2f ttl=%.2fs",
            self.device_number,
            direction,
            command["sequence"],
            x,
            y,
            wz,
            remaining,
        )

    # ----------------------------------------------------------------- state
    def _enqueue_state(self, command):
        desired = command["state"]
        now = time.monotonic()
        with self.lock:
            command["_stop_serial"] = self.stop_serial
            self.session_end_at = 0.0
            self.active = True
            self.last_activity = now
            self.last_state_cmd = desired
            self.last_state_at = now
        while True:
            try:
                self.queue.put_nowait(command)
                break
            except queue.Full:
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    pass
        rospy.loginfo(
            "control bridge: state=%s(%s) queued seq=%s",
            desired,
            proto.STATE_LABELS.get(desired, desired),
            command["sequence"],
        )
        self._publish_status(force=True)

    def _worker_loop(self):
        while not self.stop_event.is_set():
            try:
                command = self.queue.get(timeout=0.1)
            except queue.Empty:
                continue
            if self.stop_event.is_set():
                break
            try:
                self._run_state(command)
            except Exception as exc:
                rospy.logerr("control bridge: state command failed: %s", exc)

    def _run_state(self, command):
        if command.get("_stop_serial") != self.stop_serial:
            rospy.logwarn(
                "control bridge: state cmd seq=%s superseded by STOP, dropped",
                command["sequence"],
            )
            return

        if not self._accept_session(command):
            rospy.logwarn(
                "control bridge: stale state cmd seq=%s dropped", command["sequence"]
            )
            return

        remaining = proto.remaining_ttl(command["expires_at"], self.state_ttl)
        if remaining <= 0.0:
            rospy.logwarn(
                "control bridge: expired state cmd seq=%s dropped", command["sequence"]
            )
            return

        desired = command["state"]
        self.state_serial += 1
        serial = self.state_serial
        with self.lock:
            self.state_busy = True
            self.abort_state = False
        try:
            self._execute_state(desired, serial)
        finally:
            with self.lock:
                self.state_busy = False
                self.last_activity = time.monotonic()
            self._publish_status(force=True)

    def _execute_state(self, desired, serial):
        """零速 -> 按厂商语义注入脉冲 -> 短静默。

        Mini Pi 底座没有状态回执，所以“发出去”即视为完成：
        这里只保证脉冲语义正确，不等待、不重试、不纠错。
        """
        self._hold_zero(self.zero_hold)
        if self._state_aborted(serial):
            rospy.logwarn("control bridge: state=%s aborted by stop", desired)
            return

        fields, repeat = proto.joy_pulse_for_state(desired)
        rospy.loginfo(
            "control bridge: state=%s(%s) pulse %s repeat=%d",
            desired,
            proto.STATE_LABELS.get(desired, desired),
            fields,
            repeat,
        )
        if not self._send_pulse(fields, repeat, serial):
            rospy.logwarn("control bridge: state=%s pulse aborted by stop", desired)
            return

        # 厂商 start/rb 的 joyCallback 内部会 sleep 1.5s；这里留一小段静默，
        # 让状态机把动作接过去，避免紧跟着的 move 把刚起的动作打断。
        deadline = time.monotonic() + self.state_settle
        while time.monotonic() < deadline:
            if self._state_aborted(serial):
                return
            with self.lock:
                self.last_activity = time.monotonic()
                self.active = True
                self.cmd_deadline = 0.0
                self.twist = (0.0, 0.0, 0.0)
                self.halt_until = time.monotonic() + self.stop_hold
            time.sleep(0.05)
        rospy.loginfo(
            "control bridge: state=%s(%s) done (no feedback on Mini Pi, verify visually)",
            desired,
            proto.STATE_LABELS.get(desired, desired),
        )

    def _state_aborted(self, serial):
        return (
            self.stop_event.is_set()
            or self.abort_state
            or serial != self.state_serial
        )

    def _send_pulse(self, fields, repeat, serial):
        for index in range(repeat):
            if self._state_aborted(serial):
                return False
            if self.dry_run:
                rospy.loginfo(
                    "control bridge: [dry-run] joy pulse %s (%d/%d)",
                    fields,
                    index + 1,
                    repeat,
                )
            else:
                message = Joy()
                for key, value in fields.items():
                    setattr(message, key, float(value))
                self.joy_pub.publish(message)
            time.sleep(self.pulse_period)
        return True

    def _hold_zero(self, seconds):
        now = time.monotonic()
        with self.lock:
            self.active = True
            self.last_activity = now
            self.twist = (0.0, 0.0, 0.0)
            self.cmd_deadline = 0.0
            self.halt_until = now + max(0.2, seconds)
        time.sleep(seconds + 0.05)

    # -------------------------------------------------------------- watchdog
    def _motion_loop(self):
        period = 1.0 / max(1.0, self.publish_hz)
        while not self.stop_event.is_set():
            now = time.monotonic()
            with self.lock:
                if self.active and now - self.last_activity > self.session_idle:
                    self.active = False
                    self.motion_state = "idle"
                    rospy.loginfo("control bridge: session idle, back to teleop")
                if self.active and self.session_end_at and now >= self.session_end_at:
                    self.active = False
                    self.session_end_at = 0.0
                    self.motion_state = "idle"
                    rospy.loginfo(
                        "control bridge: session ended after STOP, back to teleop"
                    )
                # 800ms 看门狗：独立于 MQTT 回调，超时后持续输出零速
                if (
                    self.active
                    and self.cmd_deadline > 0.0
                    and now >= self.cmd_deadline
                ):
                    if self.motion_state not in ("idle", "stopping"):
                        rospy.loginfo(
                            "control bridge: [%s] motion deadline expired (%.0fms) "
                            "-> zero velocity",
                            self.device_number,
                            self.move_ttl * 1000.0,
                        )
                    self.cmd_deadline = 0.0
                    self.motion_state = "idle"
                active = self.active
                halt_until = self.halt_until
                deadline = self.cmd_deadline
                twist = self.twist

            if active:
                if now < halt_until or now >= deadline:
                    command = (0.0, 0.0, 0.0)
                else:
                    command = twist
                message = Twist()
                message.linear.x = command[0]
                message.linear.y = command[1]
                message.linear.z = self.boost_z
                message.angular.z = command[2]
                if not self.dry_run:
                    self.cmd_pub.publish(message)

            self._publish_status()
            # 心跳：即使状态没变也定期重发，便于现场 rosbag/排查
            if now - self.last_status_at >= self.status_heartbeat:
                self._publish_status(force=True)
            self.stop_event.wait(period)

    def _publish_status(self, force=False):
        payload = {
            "active": bool(self.active),
            "state": self._current_state(),
            "mqtt": bool(self.mqtt_connected),
            "session": proto.mask_session(self.session_id),
            "seq": self.last_seq,
            "motion": self.motion_state,
            "busy": bool(self.state_busy),
            "dry_run": bool(self.dry_run),
            "rejects": self.reject_count,
            "state_source": self._state_source(),
            "fsm": self.fsm_code,
            "fsm_name": proto.fsm_state_name(self.fsm_code),
            "last_state": self.last_state_cmd,
            "last_state_age_s": round(time.monotonic() - self.last_state_at, 2)
            if self.last_state_at
            else None,
        }
        text = json.dumps(payload, sort_keys=True)
        if not force and text == self.last_status:
            return
        self.last_status = text
        self.last_status_at = time.monotonic()
        self.status_pub.publish(String(data=text))

    # ---------------------------------------------------------------- helper
    def _on_fsm(self, message):
        changed = False
        with self.state_lock:
            code = int(message.data)
            changed = code != self.fsm_code
            self.fsm_code = code
            self.fsm_at = time.monotonic()
        if changed:
            rospy.loginfo(
                "control bridge: fsm=%d (%s)", code, proto.fsm_state_name(code)
            )

    def _state_source(self):
        """行为状态的来源：Mini Pi 上只有 fsm（无 state_info）。"""
        with self.state_lock:
            code = self.fsm_code
            at = self.fsm_at
        if (
            proto.fsm_fallback_state(
                code,
                time.monotonic() - at if at else None,
                self.state_fsm_timeout,
                self.state_fsm_fallback,
            )
            is not None
        ):
            return "fsm"
        return None

    def _current_state(self):
        with self.state_lock:
            code = self.fsm_code
            at = self.fsm_at
        fallback = proto.fsm_fallback_state(
            code,
            time.monotonic() - at if at else None,
            self.state_fsm_timeout,
            self.state_fsm_fallback,
        )
        if fallback is None:
            return None
        self.log_state_source.warn(
            "control bridge: state from /fsm_state=%s(%s) -> %r",
            code,
            proto.fsm_state_name(code),
            fallback,
        )
        return fallback

    # ------------------------------------------------------------------ main
    def start(self):
        self.motion_thread.start()
        self.worker_thread.start()
        rospy.on_shutdown(self.shutdown)
        self.mqtt_client.connect_async(
            self.mqtt_host, self.mqtt_port, keepalive=self.mqtt_keepalive
        )
        self.mqtt_client.loop_start()
        rospy.loginfo(
            "control bridge: mqtt %s:%s, waiting for commands",
            self.mqtt_host,
            self.mqtt_port,
        )

    def shutdown(self):
        if self.shutdown_started:
            return
        self.shutdown_started = True
        self.stop_event.set()
        with self.lock:
            self.active = False
            self.motion_state = "idle"
            self.state_serial += 1  # 让姿态脉冲线程尽快退出
        if not self.dry_run:
            message = Twist()
            message.linear.z = self.boost_z
            for _ in range(3):
                self.cmd_pub.publish(message)
                time.sleep(0.02)
        try:
            self.mqtt_client.disconnect()
        except Exception:
            pass
        try:
            self.mqtt_client.loop_stop()
        except Exception:
            pass
        self.motion_thread.join(timeout=2.0)
        self.worker_thread.join(timeout=2.0)
        rospy.loginfo("control bridge: stopped")


def main():
    rospy.init_node("control_bridge", anonymous=False)
    try:
        bridge = ControlBridge()
    except Exception as exc:
        rospy.logfatal("control bridge: init failed: %s", exc)
        sys.exit(1)
    bridge.start()
    rospy.spin()


if __name__ == "__main__":
    main()
