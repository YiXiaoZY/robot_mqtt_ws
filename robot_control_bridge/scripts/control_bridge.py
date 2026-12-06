#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""WonderMeet 机器人侧控制桥（wondermeet.control.v1）。

职责：
  - 只订阅 <prefix>/<device>/control（QoS1），绝不向控制话题发布
  - 验签 -> 字段校验 -> 会话/序号/TTL -> 执行
  - move: 转成 /cmd_vel_web（由 cmd_vel_mux 仲裁后写 /cmd_vel）
  - state: 零速后向 /joy_msg_web 注入厂商组合键脉冲
  - stop: 回调线程内立即置停；独立线程 20Hz 输出零速（800ms 看门狗）
"""

import collections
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
from sensor_msgs.msg import Joy as RawJoy
from std_msgs.msg import String, Int32

from sim2real_msg.msg import Joy, StateInfo

import control_protocol as proto
from joy_combo import ComboDetector, RawJoyAdapter

# 厂商只在启动时播一次的 "init" 占位态，不能当"已知状态"用（见 docs/dance1.md §10.4）
UNKNOWN_STATES = frozenset(("", "init"))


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

        self.device_number = rospy.get_param("~device_number", "HT-004")
        self.brand = rospy.get_param("~brand", proto.BRAND)
        self.model = rospy.get_param("~model", "Mini Hi_Plus")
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

        # ---- 群控（2026-12-04）：group- 会话只允许原地转向 ----
        self.group_turn_only = bool(rospy.get_param("~group/turn_only", True))
        self.group_session_log_s = float(
            rospy.get_param("~group/session_log_s", 5.0)
        )

        self.move_ttl = float(rospy.get_param("~timeouts/move_ttl_ms", 800)) / 1000.0
        self.state_ttl = (
            float(rospy.get_param("~timeouts/state_ttl_ms", 30000)) / 1000.0
        )
        self.stop_ttl = (
            float(rospy.get_param("~timeouts/stop_ttl_ms", 5000)) / 1000.0
        )
        self.session_idle = float(rospy.get_param("~timeouts/session_idle_s", 3.0))
        self.state_settle = float(rospy.get_param("~timeouts/state_settle_s", 1.8))
        self.state_retries = int(
            rospy.get_param("~timeouts/state_verify_retries", 1)
        )
        self.publish_hz = float(rospy.get_param("~timeouts/publish_hz", 20.0))
        self.clock_skew_warn = float(
            rospy.get_param("~timeouts/clock_skew_warn_s", 1.0)
        )
        self.stop_hold = 0.2

        # ---------------- 动作（dance-1） ----------------
        self.action_ttl = (
            float(rospy.get_param("~timeouts/action_ttl_ms", 10000)) / 1000.0
        )
        self.action_pulse_count = max(
            1, int(rospy.get_param("~actions/pulse_count", 1))
        )
        self.action_pulse_period = float(
            rospy.get_param("~actions/pulse_period_s", 0.06)
        )
        self.action_zero_hold = float(rospy.get_param("~actions/zero_hold_s", 0.25))
        # dance-1 = 厂商 byd_bb（motion_len 1000.2 帧，loop=false，back_to_walk=true），
        # 实测时长待联调标定；到时间后仅释放动作锁，不向机器人下发任何"停止"。
        self.dance_duration = float(
            rospy.get_param("~actions/dance_1/duration_s", 30.0)
        )
        self.dance_max = float(rospy.get_param("~actions/dance_1/max_s", 45.0))
        # 舞毕判定（2026-12-06）：byd_bb = 1000.2 帧 @ rl_ctrl_f=50Hz ≈ 20s，
        # 之前固定等 duration_s(30s) + session_idle(3s)，舞毕后手柄还被压十几秒。
        # 现在以厂商 /sim2real_state_info 的状态切换为准：
        #   running(policy=byd_bb) -> post policy change -> running(policy=amp)
        # 收到结束信号立即释放动作锁与 web 优先权；完全收不到状态切换时才退回固定窗口。
        self.dance_state_detect = bool(
            rospy.get_param("~actions/dance_1/state_detect", True)
        )
        self.dance_vendor_policy = rospy.get_param(
            "~actions/dance_1/vendor_policy", "byd_bb"
        )
        # 注入后先观察一小段，避免把上一条动作残留的 post policy change 当舞毕
        self.dance_min_hold = float(
            rospy.get_param("~actions/dance_1/min_hold_s", 0.5)
        )
        # 动作结束后立刻把手柄交还（不再等 session_idle）；平台刚下发过指令
        # （管理员已接管）则保持 web 优先，避免和平台抢控制。
        self.action_release_hold = float(
            rospy.get_param("~actions/release_hold_s", 1.5)
        )
        self.last_platform_cmd_at = 0.0

        # ---------------- 手柄组合键 ----------------
        self.joy_enabled = bool(rospy.get_param("~joy/enabled", True))
        self.joy_source = rospy.get_param("~joy/source", "joy_msg")
        self.joy_topic = rospy.get_param("~joy/topic", "/joy_msg_teleop")
        self.joy_debounce = (
            float(rospy.get_param("~joy/debounce_ms", 80)) / 1000.0
        )
        self.joy_min_interval = (
            float(rospy.get_param("~joy/min_interval_ms", 1500)) / 1000.0
        )
        self.raw_joy_adapter = RawJoyAdapter(
            lt_index=int(rospy.get_param("~joy/lt_index", 2)),
            rt_index=int(rospy.get_param("~joy/rt_index", 5)),
            dpad_up_index=int(rospy.get_param("~joy/dpad_up_index", 7)),
            pressed_threshold=float(rospy.get_param("~joy/pressed_threshold", 0.5)),
        )
        self.status_heartbeat = float(rospy.get_param("~status/heartbeat_s", 2.0))
        # /sim2real_state_info 只在状态切换时发布；桥晚于切换启动时会一直拿到 None，
        # 导致 move/action 被"need running"误拒。用 /fsm_state 兜底（详见 control_protocol）。
        self.fsm_topic = rospy.get_param("~fsm_topic", "/fsm_state")
        self.state_fsm_fallback = bool(rospy.get_param("~state/fsm_fallback", True))
        self.state_fsm_timeout = float(rospy.get_param("~state/fsm_timeout_s", 3.0))

        self.control_topic_pub = rospy.get_param(
            "~topics/cmd_vel_web", "/cmd_vel_web"
        )
        self.joy_topic_pub = rospy.get_param("~topics/joy_msg_web", "/joy_msg_web")
        self.state_info_topic = rospy.get_param(
            "~topics/state_info", "/sim2real_state_info"
        )

        self.secret = load_token().encode("utf-8")
        self.log_reject = RateLimitedLog(1.0)
        self.log_action = RateLimitedLog(1.0)
        self.log_move = RateLimitedLog(1.0)
        self.log_clock = RateLimitedLog(5.0)
        self.log_group = RateLimitedLog(self.group_session_log_s)
        self.reject_count = 0

        self.lock = threading.RLock()
        self.state_lock = threading.Lock()
        self.robot_state = None
        self.fsm_code = None
        self.fsm_at = 0.0
        # /sim2real_state_info 全量快照：舞毕判定依赖厂商的状态切换
        # （policy=amp -> lr/pre policy change -> byd_bb -> post policy change -> amp）
        self.policy_name = ""
        self.policy_file = ""
        self.state_info_seq = 0
        self.state_history = collections.deque(maxlen=64)
        self.log_state_source = RateLimitedLog(60.0)

        self.active = False
        self.last_activity = 0.0
        self.session_id = None
        self.last_seq = -1
        self.twist = (0.0, 0.0, 0.0)
        self.cmd_deadline = 0.0
        self.halt_until = 0.0
        self.state_busy = False
        self.abort_state = False
        self.stop_serial = 0
        self.session_end_at = 0.0

        # 群控：最近一次 stop 的平台时刻（issued_at），用于丢弃 stop 之后才
        # 到达、但签发时间早于 stop 的旧 move（docs/2026-12-04.md §2.3）。
        self.last_stop_issued_at = None
        self.last_stop_at = 0.0
        self.motion_state = "idle"

        # 动作执行器：独立线程 + 非阻塞锁，保证 MQTT/ROS 回调不被动作阻塞
        self.action_lock = threading.Lock()
        self.action_busy = False
        self.action_serial = 0
        self.action_info = None
        self.action_thread = None
        self.detector = ComboDetector(
            debounce_s=self.joy_debounce, min_interval_s=self.joy_min_interval
        )
        self.joy_frames = 0
        self.last_joy_at = 0.0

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
        rospy.Subscriber(
            self.state_info_topic, StateInfo, self._on_state_info, queue_size=1
        )
        rospy.Subscriber(self.fsm_topic, Int32, self._on_fsm, queue_size=1)
        if self.joy_enabled:
            if self.joy_source == "raw":
                rospy.Subscriber(
                    self.joy_topic, RawJoy, self._on_raw_joy, queue_size=5
                )
            else:
                rospy.Subscriber(
                    self.joy_topic, Joy, self._on_joy, queue_size=5
                )
            rospy.loginfo(
                "control bridge: joy combo source=%s topic=%s debounce=%.0fms "
                "min_interval=%.0fms",
                self.joy_source,
                self.joy_topic,
                self.joy_debounce * 1000.0,
                self.joy_min_interval * 1000.0,
            )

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
            ), clean_session=True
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
        # 断连立即零速，不等重连、不等下一条消息（docs/2026-12-04.md §2.5）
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
            if exc.code == "bad_action_id":
                # 未知动作必须单独告警（安全相关），不与其他坏报文共用限频窗口
                self.log_action.warn(
                    "control bridge: [%s] unknown action_id rejected (%s), total=%d",
                    self.device_number,
                    exc.message,
                    self.reject_count,
                )
            else:
                self.log_reject.warn(
                    "control bridge: [%s] invalid command (%s: %s)",
                    self.device_number,
                    exc.code,
                    exc.message,
                )
            return

        self._check_clock_skew(command)
        # 最近一次平台指令时刻：动作结束后据此判断"管理员是否已接管"
        self.last_platform_cmd_at = time.monotonic()

        if command["action"] == proto.ACTION_STOP:
            self._handle_stop(command)
        elif command["action"] == proto.ACTION_MOVE:
            self._handle_move(command)
        elif command["action"] == proto.ACTION_ACTION:
            self._handle_action_cmd(command)
        else:
            self._enqueue_state(command)

    def _check_clock_skew(self, command):
        skew = (
            time.time() - command["issued_at"].timestamp()
        )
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
                if proto.is_group_session(command["session_id"]):
                    # 群控每 300ms 刷新就是一个新会话，日志必须限频
                    self.log_group.info(
                        "control bridge: new GROUP session %s",
                        proto.mask_session(command["session_id"]),
                    )
                else:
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
            self.action_serial += 1  # 使正在执行的动作线程立即失效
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
            rospy.logwarn("control bridge: STOP dropped %d pending state cmd(s)", dropped)
        rospy.logwarn(
            "control bridge: [%s] STOP session=%s seq=%s (priority, TTL/seq ignored)",
            self.device_number,
            proto.mask_session(command["session_id"]),
            command["sequence"],
        )
        self._publish_status(force=True)

    # ---------------------------------------------------------------- action
    def _handle_action_cmd(self, command):
        """平台 action 指令（MQTT 回调线程内，只做校验+投递，不阻塞）。"""
        action_id = command["action_id"]
        remaining = proto.action_ttl(
            command["expires_at"], command["issued_at"], self.action_ttl
        )
        if remaining <= 0.0:
            self.log_reject.warn(
                "control bridge: [%s] expired action %s seq=%s (expires_at=%s) dropped",
                self.device_number,
                action_id,
                command["sequence"],
                command["expires_at"].isoformat(),
            )
            return
        if not self._accept_session(command):
            self.log_reject.warn(
                "control bridge: [%s] stale action %s seq=%s (last=%s) dropped",
                self.device_number,
                action_id,
                command["sequence"],
                self.last_seq,
            )
            return
        rospy.loginfo(
            "control bridge: ACTION %s received session=%s seq=%s "
            "issued_at=%s expires_at=%s ttl=%.2fs",
            action_id,
            proto.mask_session(command["session_id"]),
            command["sequence"],
            command["issued_at"].isoformat(),
            command["expires_at"].isoformat(),
            remaining,
        )
        self.start_action(action_id, source="platform")

    def _on_joy(self, message):
        """sim2real_msg/Joy（默认 /joy_msg_teleop，映射后与厂商同源）。"""
        self.joy_frames += 1
        self.last_joy_at = time.monotonic()
        self._feed_combo(proto.is_dance_combo(message))

    def _on_raw_joy(self, message):
        """sensor_msgs/Joy（原始 /joy，轴上取索引判定）。"""
        self.joy_frames += 1
        self.last_joy_at = time.monotonic()
        self._feed_combo(self.raw_joy_adapter.combo_active(message))

    def _feed_combo(self, active):
        verdict = self.detector.update(active, time.monotonic())
        if verdict is None:
            return
        if verdict != "ok":
            rospy.logwarn(
                "control bridge: joy combo lt+rt+dpad_up dropped (%s, last %.0fms ago)",
                verdict,
                (time.monotonic() - (self.detector.last_fire or 0.0)) * 1000.0,
            )
            return
        rospy.loginfo(
            "control bridge: joy combo lt+rt+dpad_up detected -> action dance-1"
        )
        self.start_action("dance-1", source="joystick")

    def start_action(self, action_id, source):
        """单次执行入口（平台 action 与手柄组合键共用）。

        只做非阻塞检查并起独立线程；状态机/注入/超时全部在动作线程里，
        保证 MQTT 回调与 /joy 回调都不会被动作拖住。
        """
        if action_id not in proto.ACTION_IDS:
            rospy.logerr(
                "control bridge: unknown action_id %r from %s, dropped", action_id, source
            )
            return False
        if self.stop_event.is_set():
            return False
        if not self.action_lock.acquire(False):
            info = self.action_info or {}
            rospy.logwarn(
                "control bridge: action %s from %s dropped, %s already running "
                "(source=%s, %.1fs)",
                action_id,
                source,
                info.get("action_id", "?"),
                info.get("source", "?"),
                time.monotonic() - info.get("started_mono", time.monotonic()),
            )
            return False

        with self.lock:
            self.action_serial += 1
            serial = self.action_serial
            self.active = True
            self.last_activity = time.monotonic()
            self.session_end_at = 0.0
        self.action_busy = True
        self.action_info = {
            "action_id": action_id,
            "label": proto.ACTION_LABELS.get(action_id, action_id),
            "source": source,
            "phase": "starting",
            "started_at": time.time(),
            "started_mono": time.monotonic(),
            "duration_s": 0.0,
            "result": None,
        }
        self._publish_status(force=True)

        thread = threading.Thread(
            target=self._action_thread_main,
            args=(action_id, source, serial),
            name="action-%s" % action_id,
        )
        thread.daemon = True
        self.action_thread = thread
        thread.start()
        return True

    def _action_thread_main(self, action_id, source, serial):
        try:
            self._run_action(action_id, source, serial)
        finally:
            self.action_info = None
            self.action_busy = False
            try:
                self.action_lock.release()
            except RuntimeError:
                pass
            self._publish_status(force=True)

    def run_action(self, action_id, source="call"):
        """同步执行一个动作（阻塞直到动作结束），返回 ActionResult dict。

        正常路径用 start_action()（异步）；本函数供测试/联调脚本直接调用。
        """
        if not self.action_lock.acquire(False):
            return {
                "ok": False,
                "action_id": action_id,
                "source": source,
                "reason": "busy",
            }
        with self.lock:
            self.action_serial += 1
            serial = self.action_serial
            self.active = True
            self.last_activity = time.monotonic()
        self.action_busy = True
        try:
            return self._run_action(action_id, source, serial)
        finally:
            self.action_busy = False
            self.action_info = None
            self.action_lock.release()
            self._publish_status(force=True)

    def _action_aborted(self, serial):
        return self.stop_event.is_set() or serial != self.action_serial

    def _run_action(self, action_id, source, serial):
        """动作执行体（独立线程）：零速 -> 注入组合键 -> 有界等待 -> 收尾。"""
        started = time.monotonic()
        result = {
            "ok": False,
            "action_id": action_id,
            "source": source,
            "reason": None,
            "started_at": time.time(),
            "ended_at": None,
            "duration_s": 0.0,
        }
        try:
            rospy.loginfo(
                "control bridge: action %s START source=%s", action_id, source
            )

            # 1) 先给零速，确保动作启动前没有任何残留速度
            self._hold_zero(self.action_zero_hold)
            if self._action_aborted(serial):
                result["reason"] = "aborted_before_start"
                return result

            # 2) 前置状态机：只有 running（已使能行走）才允许动作
            current = self._current_state()
            if current is None:
                current = self._wait_for_known_state(1.0)
            if current != "running":
                rospy.logwarn(
                    "control bridge: action %s rejected, robot state=%r (need running)",
                    action_id,
                    current,
                )
                result["reason"] = "bad_state:%r" % (current,)
                return result

            # 3) 注入厂商组合键（单条足够，重复只会被厂商当作 already looping）
            if not self._inject_action_pulse(action_id, serial):
                result["reason"] = "inject_aborted"
                return result

            # 4) 有界等待：dance-1 动作本体由厂商策略执行，桥上不干预，
            #    期间以 20Hz 零速保持会话活跃（mux 处于 web 优先，屏蔽手柄帧）。
            #    结束条件优先看厂商状态切换（舞毕立刻放权），固定窗口只作兜底。
            window = min(self.dance_max, max(self.dance_duration, 0.5))
            deadline = started + window
            baseline = self._state_baseline()
            signal = None
            while True:
                if self._action_aborted(serial):
                    result["reason"] = "aborted_by_stop"
                    rospy.logwarn(
                        "control bridge: action %s interrupted by STOP; "
                        "vendor policy is not safely abortable, it will finish "
                        "on its own (hardware e-stop remains the only immediate stop)",
                        action_id,
                    )
                    break
                if (
                    self.dance_state_detect
                    and time.monotonic() - started >= self.dance_min_hold
                ):
                    signal = self._dance_end_signal(baseline)
                    if signal:
                        result["ok"] = True
                        break
                if time.monotonic() >= deadline:
                    result["ok"] = True
                    break
                self._touch_zero_activity()
                time.sleep(0.05)
            result["end_signal"] = signal or "window_timeout"
            if signal:
                rospy.loginfo(
                    "control bridge: action %s done by vendor state (%s) after %.2fs",
                    action_id,
                    signal,
                    time.monotonic() - started,
                )
            else:
                rospy.logwarn(
                    "control bridge: action %s hit %.1fs window without a vendor "
                    "state change (policy=%r); releasing to teleop anyway",
                    action_id,
                    window,
                    baseline[2],
                )

            result["ok"] = result["reason"] is None
            return result
        except Exception as exc:  # 防御：动作线程异常不能影响桥
            rospy.logerr("control bridge: action %s failed: %s", action_id, exc)
            result["reason"] = "error:%s" % (exc,)
            return result
        finally:
            # 收尾：补一条全零 joy 帧，避免厂商侧残留“按住”状态
            self._send_neutral_joy()
            now = time.monotonic()
            released = False
            with self.lock:
                self.last_activity = now
                # 舞毕立刻把手柄交还：不再等 session_idle(3s)。平台刚下发过
                # 指令（管理员已接管）则保持 web 优先，避免和平台抢控制。
                if now - self.last_platform_cmd_at >= self.action_release_hold:
                    released = self.active
                    self.active = False
                    self.session_end_at = 0.0
                    self.motion_state = "idle"
            if released:
                rospy.loginfo(
                    "control bridge: action %s over -> web session released, "
                    "teleop takes over once mux web_hold expires",
                    action_id,
                )
            result["ended_at"] = time.time()
            result["duration_s"] = time.monotonic() - started
            if self.action_info is not None and self.action_info.get("source") == source:
                self.action_info["phase"] = "idle" if result["ok"] else "failed"
                self.action_info["result"] = result.get("reason")
                self.action_info["duration_s"] = result["duration_s"]
            rospy.loginfo(
                "control bridge: action %s END source=%s ok=%s reason=%s end=%s "
                "duration=%.2fs",
                action_id,
                source,
                result["ok"],
                result["reason"],
                result.get("end_signal"),
                result["duration_s"],
            )
            self._publish_status(force=True)
            return result

    def _inject_action_pulse(self, action_id, serial):
        fields = proto.dance1_joy_fields()
        for index in range(self.action_pulse_count):
            if self._action_aborted(serial):
                return False
            if self.dry_run:
                rospy.loginfo(
                    "control bridge: [dry-run] action %s joy pulse %s (%d/%d)",
                    action_id,
                    fields,
                    index + 1,
                    self.action_pulse_count,
                )
            else:
                self.joy_pub.publish(self._build_joy(fields))
            time.sleep(self.action_pulse_period)
        return True

    def _send_neutral_joy(self):
        if self.dry_run:
            return
        try:
            self.joy_pub.publish(self._build_joy({}))
        except Exception as exc:
            rospy.logwarn("control bridge: neutral joy publish failed: %s", exc)

    def _build_joy(self, fields):
        message = Joy()
        for key, value in fields.items():
            setattr(message, key, float(value))
        return message

    def _touch_zero_activity(self):
        now = time.monotonic()
        with self.lock:
            self.active = True
            self.last_activity = now
            self.twist = (0.0, 0.0, 0.0)
            self.cmd_deadline = 0.0
            self.halt_until = now + self.stop_hold

    # ------------------------------------------------------------------ move
    def _handle_move(self, command):
        if self.action_busy:
            # 需求 6.5：动作进行中收到的 move 一律忽略并记录（不中断动作、不排队）
            self.log_move.warn(
                "control bridge: [%s] move seq=%s ignored while action %s is running",
                self.device_number,
                command["sequence"],
                (self.action_info or {}).get("action_id", "?"),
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
        group = proto.is_group_session(command["session_id"])
        reason, remaining = proto.evaluate_move(
            command,
            self.move_ttl,
            self.last_stop_issued_at,
            self.group_turn_only,
        )
        if reason == "group_direction":
            # 群控只允许原地转向；forward/backward/left/right 一律不转发给 ROS
            self.log_reject.warn(
                "control bridge: [%s] group move direction=%r rejected "
                "(turn_left/turn_right only)",
                self.device_number,
                direction,
            )
            return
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
            "control bridge: [%s] move %s seq=%s vx=%.2f vy=%.2f wz=%.2f "
            "ttl=%.2fs group=%s",
            self.device_number,
            direction,
            command["sequence"],
            x,
            y,
            wz,
            remaining,
            group,
        )

    # ----------------------------------------------------------------- state
    def _enqueue_state(self, command):
        if self.action_busy:
            rospy.logwarn(
                "control bridge: state=%s seq=%s ignored, action %s in progress "
                "(stop has higher priority)",
                command["state"],
                command["sequence"],
                (self.action_info or {}).get("action_id", "?"),
            )
            return
        now = time.monotonic()
        with self.lock:
            command["_stop_serial"] = self.stop_serial
            self.session_end_at = 0.0
            self.active = True
            self.last_activity = now
        while True:
            try:
                self.queue.put_nowait(command)
                break
            except queue.Full:
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    pass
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
        with self.lock:
            self.state_busy = True
            self.abort_state = False
        try:
            self._execute_state(desired)
        finally:
            with self.lock:
                self.state_busy = False
                self.last_activity = time.monotonic()
            self._publish_status(force=True)

    def _execute_state(self, desired):
        current = self._current_state()
        if current is None:
            current = self._wait_for_known_state(1.0)
        rospy.loginfo(
            "control bridge: state=%s requested (current=%r)", desired, current
        )

        if desired == "unlock":
            if current == "running":
                rospy.loginfo("control bridge: already running")
                return
            if current not in proto.STANDING_STATES:
                rospy.logwarn(
                    "control bridge: unlock rejected in state %r (need standby)", current
                )
                return
            self._hold_zero(0.25)
            if self._pulse_with_verify("unlock", current):
                rospy.loginfo("control bridge: unlock -> running")
            return

        if desired == "lock":
            if current != "running":
                rospy.loginfo(
                    "control bridge: already locked (state=%r)", current
                )
                return
            self._hold_zero(0.25)
            if self._pulse_with_verify("lock", current):
                rospy.loginfo("control bridge: lock -> standing/standby")
            return

        if desired == "stand":
            # 现场实测（2026-12-04）：站立只认 `start` 键——机器人蹲着时发
            # lt+rt+start 立刻起身（膝盖 1.55 -> 0.02，StateInfo 报 standing）；
            # 而 lt+rt+lb 在蹲姿下毫无反应（lb 是 running<->standby 的切换键，
            # 只在站立姿态下生效，见 lock/unlock 分支）。原先 running 分支发 lb，
            # 但 running 很可能来自 /fsm_state 兜底（StateInfo 事件式、重启后静默），
            # 蹲着的机器人恰好被判成 running，于是点「站立」发 lb -> 不动。
            trusted = self._state_trusted()
            if trusted and (
                current in proto.STANDING_STATES or current == "running"
            ):
                rospy.loginfo("control bridge: already standing (state=%r)", current)
                return
            self._hold_zero(0.25)
            if self._pulse_with_verify("stand", current):
                rospy.loginfo("control bridge: stand complete")
            return

        if desired == "crouch":
            if current in proto.SITTING_STATES:
                rospy.loginfo("control bridge: already sitting (state=%r)", current)
                return
            self._hold_zero(0.25)
            if self._pulse_with_verify("crouch", current):
                rospy.loginfo("control bridge: crouch complete")
            return

    def _hold_zero(self, seconds):
        now = time.monotonic()
        with self.lock:
            self.active = True
            self.last_activity = now
            self.twist = (0.0, 0.0, 0.0)
            self.cmd_deadline = 0.0
            self.halt_until = now + max(0.2, seconds)
        time.sleep(seconds + 0.05)

    def _pulse_with_verify(self, pulse_state, precondition):
        fields, repeat = proto.joy_pulse_for_state(pulse_state)
        expected = proto.expected_state_strings(pulse_state)

        attempts = 1 + max(0, self.state_retries)
        for attempt in range(attempts):
            if not self._send_pulse(fields, repeat):
                return False
            reached = self._wait_for_state(expected, self.state_settle)
            if reached:
                return True
            current = self._current_state()
            rospy.logwarn(
                "control bridge: pulse %s attempt %d/%d ended in %r (expected %s)",
                pulse_state,
                attempt + 1,
                attempts,
                current,
                sorted(expected),
            )
            if current != precondition:
                # 状态已变化但不在期望集合里：不再重试，避免来回切
                return False
        return False

    def _send_pulse(self, fields, repeat):
        for index in range(repeat):
            if self.stop_event.is_set() or self.abort_state:
                rospy.logwarn("control bridge: pulse aborted by stop")
                return False
            message = Joy()
            for key, value in fields.items():
                setattr(message, key, float(value))
            if self.dry_run:
                rospy.loginfo(
                    "control bridge: [dry-run] joy pulse %s (%d/%d)",
                    fields,
                    index + 1,
                    repeat,
                )
            else:
                self.joy_pub.publish(message)
            time.sleep(0.06)
        return True

    def _wait_for_state(self, expected, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.stop_event.is_set() or self.abort_state:
                return False
            with self.lock:
                self.last_activity = time.monotonic()
            if self._current_state() in expected:
                return True
            time.sleep(0.05)
        return self._current_state() in expected

    def _wait_for_known_state(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.stop_event.is_set() or self.abort_state:
                return None
            current = self._current_state()
            if current is not None:
                return current
            time.sleep(0.05)
        return self._current_state()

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
                    rospy.loginfo("control bridge: session ended after STOP, back to teleop")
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
            # 心跳：即使状态没变也定期重发，cmd_vel_mux 靠它判断"桥还活着"
            if now - self.last_status_at >= self.status_heartbeat:
                self._publish_status(force=True)
            self.stop_event.wait(period)

    def _publish_status(self, force=False):
        info = self.action_info
        payload = {
            "active": bool(self.active),
            "state": self._current_state(),
            "mqtt": bool(self.mqtt_connected),
            "session": proto.mask_session(self.session_id),
            "seq": self.last_seq,
            "group": proto.is_group_session(self.session_id),
            "motion": self.motion_state,
            "busy": bool(self.state_busy),
            "dry_run": bool(self.dry_run),
            "rejects": self.reject_count,
            "state_source": self._state_source(),
            "fsm": self.fsm_code,
            "action": None
            if info is None
            else {
                "id": info.get("action_id"),
                "label": info.get("label"),
                "source": info.get("source"),
                "phase": info.get("phase"),
                "duration_s": round(float(info.get("duration_s") or 0.0), 2),
                "result": info.get("result"),
                # 舞毕判定结果：post_policy_change / policy_back:* / window_timeout
                "end": info.get("end_signal"),
            },
            "policy": self.policy_name or None,
            "joy": self.detector.stats(),
        }
        text = json.dumps(payload, sort_keys=True)
        if not force and text == self.last_status:
            return
        self.last_status = text
        self.last_status_at = time.monotonic()
        self.status_pub.publish(String(data=text))

    # ---------------------------------------------------------------- helper
    def _on_state_info(self, message):
        state = (message.state or "").strip()
        policy = message.policy_name or ""
        policy_file = message.policy_file_name or ""
        with self.state_lock:
            changed = state != (self.robot_state or "") or policy != self.policy_name
            self.robot_state = message.state
            self.policy_name = policy
            self.policy_file = policy_file
            self.state_info_seq += 1
            self.state_history.append(
                (self.state_info_seq, time.monotonic(), state, policy, policy_file)
            )
        if changed:
            rospy.loginfo(
                "control bridge: state_info state=%r policy=%r file=%r",
                state,
                policy,
                policy_file,
            )

    def _state_baseline(self):
        """动作注入时刻的状态快照，用于只看"之后"的厂商状态切换。"""
        with self.state_lock:
            return (
                self.state_info_seq,
                (self.robot_state or "").strip(),
                self.policy_name,
                self.policy_file,
            )

    def _dance_end_signal(self, baseline):
        """舞是否真的结束（以厂商状态机为准），返回信号名或 None。

        判定细节在 control_protocol.dance_end_signal（纯逻辑、有单测）；
        这里只负责把 state_info 历史裁成 (seq, state, policy) 交给它。
        """
        base_seq = baseline[0]
        with self.state_lock:
            history = list(self.state_history)
        entries = [
            (seq, state, policy) for seq, _at, state, policy, _file in history
        ]
        return proto.dance_end_signal(
            entries, base_seq, self.dance_vendor_policy
        )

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
        """行为状态的来源：state_info（权威）/ fsm（兜底）/ None。"""
        with self.state_lock:
            state = self.robot_state
            code = self.fsm_code
            at = self.fsm_at
        # 厂商只在开机时播一次的 "init" 占位态不能当权威状态用，
        # 否则 master 重启后桥会一直卡在 init、拒绝一切动作与站立指令。
        if state and state not in UNKNOWN_STATES:
            return "state_info"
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

    def _state_trusted(self):
        """/sim2real_state_info 真的报过状态吗（vs 由 /fsm_state 兜底猜的）。

        兜底的 running 只说明模式机处于 EXEC_*，说明不了机器人是站着还是蹲着，
        所以带姿态语义的指令（stand）不能拿兜底值当判据，否则会把蹲姿当 running。
        """
        with self.state_lock:
            return bool(self.robot_state) and self.robot_state not in UNKNOWN_STATES

    def _current_state(self):
        with self.state_lock:
            state = self.robot_state
            code = self.fsm_code
            at = self.fsm_at
        if state and state not in UNKNOWN_STATES:
            return state
        fallback = proto.fsm_fallback_state(
            code,
            time.monotonic() - at if at else None,
            self.state_fsm_timeout,
            self.state_fsm_fallback,
        )
        if fallback is not None:
            self.log_state_source.warn(
                "control bridge: /sim2real_state_info 静默，用 /fsm_state=%s(%s) 兜底 state=%r",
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
            self.action_serial += 1  # 让动作线程尽快退出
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
        if self.action_thread is not None:
            self.action_thread.join(timeout=2.0)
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
