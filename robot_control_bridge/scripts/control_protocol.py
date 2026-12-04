#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""wondermeet.control.v1 纯协议工具（Mini Pi 版）。

本模块刻意不依赖 ROS / MQTT，便于单元测试：
  - 外层信封验签（HMAC-SHA256 over payload 原始 UTF-8 字节）
  - 内层字段校验（schema / brand / model / device_number / command）
  - TTL 计算（min(接收时间+TTL, expires_at)）
  - 平台动作 -> Twist / Joy 脉冲的映射

与 Mini Hi_Plus 版的差异（2026-12-04 Mini Pi 适配）：
  - 底座不发布 /sim2real_state_info，只有 /fsm_state；姿态动作没有“做完校验”，
    只发脉冲并记录，不阻塞、不重试。
  - 不做群控（没有 group- 会话），move 放行只看 TTL 与 stop 水位。
  - 不做 dance-1 等组合键动作（Mini Pi 无动作库/配置）。
"""

import datetime
import hashlib
import hmac
import json

SCHEMA = "wondermeet.control.v1"
BRAND = "hightorque"

ACTION_MOVE = "move"
ACTION_STATE = "state"
ACTION_STOP = "stop"
ACTIONS = (ACTION_MOVE, ACTION_STATE, ACTION_STOP)

DIRECTIONS = (
    "forward",
    "backward",
    "left",
    "right",
    "turn_left",
    "turn_right",
)

STATES = ("stand", "unlock", "lock", "crouch")
STATE_LABELS = {
    "stand": "站立",
    "unlock": "解锁",
    "lock": "锁定",
    "crouch": "蹲下",
}

SPEED_DEFAULT = "default"
EMERGENCY_SESSION = "emergency-stop"

MAX_ENVELOPE_BYTES = 16 * 1024
MAX_SESSION_ID_LEN = 64
MIN_SESSION_ID_LEN = 8
MAX_SEQUENCE = 2 ** 31 - 1

# ---- /fsm_state（std_msgs/Int32）----
# Mini Pi 底座没有 /sim2real_state_info，唯一的运行状态来源是 /fsm_state。
# 只有“正在执行行走策略”的三个模式才视为 running（/cmd_vel 在这些模式下生效）。
FSM_NAMES = {
    0: "INIT",
    1: "ERROR",
    2: "CANDIDATE_DEFAULT",
    3: "CANDIDATE_CUSTOM",
    4: "CANDIDATE_REMOTE",
    5: "EXEC_DEFAULT",
    6: "EXEC_CUSTOM",
    7: "EXEC_REMOTE",
    8: "PROTECTION_SHUTDOWN",
    9: "CANDIDATE_CALIBRATION",
    10: "EXEC_CALIBRATING",
    11: "EXEC_CALIBRATION_SUCCESSFULLY",
    12: "EXEC_CALIBRATION_FAILED",
    13: "CANDIDATE_TEACHING",
    14: "EXEC_TEACHING",
    15: "CANDIDATE_DEVELOP",
    16: "EXEC_DEVELOP",
}

# PROTECTION_SHUTDOWN(8) 及其它模式一律不兜底 —— 宁可拒绝，不可误动作。
FSM_EXECUTING_STATES = {5: "running", 6: "running", 7: "running"}


def fsm_state_name(code):
    """/fsm_state 数值 → 模式名（日志/状态展示用）。"""
    if code is None:
        return None
    try:
        return FSM_NAMES.get(int(code), "UNKNOWN(%s)" % code)
    except (TypeError, ValueError):
        return None


def fsm_fallback_state(code, age_s, timeout_s, enabled=True):
    """用 /fsm_state 推算行为状态；不可用/过期/不安全时返回 None。

    code: /fsm_state 数值；age_s: 距最近一次 fsm 消息的秒数；timeout_s: 允许的最大时延。
    """
    if not enabled or code is None:
        return None
    if timeout_s > 0 and (age_s is None or age_s > timeout_s):
        return None
    try:
        return FSM_EXECUTING_STATES.get(int(code))
    except (TypeError, ValueError):
        return None


class ProtocolError(Exception):
    """带错误码的协议异常，便于日志/测试断言。"""

    def __init__(self, code, message):
        super(ProtocolError, self).__init__(message)
        self.code = code
        self.message = message


def parse_utc(value):
    """解析 UTC ISO 8601（支持微秒与 +00:00 / Z 后缀）。"""
    if not isinstance(value, str) or not value.strip():
        raise ProtocolError("bad_time", "timestamp must be a non-empty string")
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    try:
        parsed = datetime.datetime.fromisoformat(text)
    except ValueError:
        raise ProtocolError("bad_time", "invalid ISO 8601 timestamp: %r" % value)
    if parsed.tzinfo is None:
        raise ProtocolError("bad_time", "timestamp must carry a timezone")
    return parsed.astimezone(datetime.timezone.utc)


def sign_payload(payload, secret):
    """给测试/工具用：返回小写 hex 签名。"""
    if isinstance(payload, str):
        payload = payload.encode("utf-8")
    if isinstance(secret, str):
        secret = secret.encode("utf-8")
    return hmac.new(secret, payload, hashlib.sha256).hexdigest()


def verify_envelope(raw, secret, max_bytes=MAX_ENVELOPE_BYTES):
    """校验外层信封，返回 (inner_dict, payload_str)。

    顺序严格：先限长、再验签、最后才 json.loads 内层。
    """
    if isinstance(raw, str):
        raw = raw.encode("utf-8")
    if not isinstance(raw, (bytes, bytearray)):
        raise ProtocolError("bad_envelope", "payload must be bytes")
    if len(raw) > max_bytes:
        raise ProtocolError("too_large", "envelope exceeds %d bytes" % max_bytes)

    try:
        envelope = json.loads(bytes(raw))
    except (ValueError, TypeError):
        raise ProtocolError("bad_envelope", "envelope is not valid JSON")
    if not isinstance(envelope, dict):
        raise ProtocolError("bad_envelope", "envelope must be an object")

    payload = envelope.get("payload")
    signature = envelope.get("signature")
    if not isinstance(payload, str) or not isinstance(signature, str):
        raise ProtocolError("bad_envelope", "payload/signature must be strings")
    if len(signature) != 64:
        raise ProtocolError("bad_signature", "signature must be 64 hex chars")

    if isinstance(secret, str):
        secret = secret.encode("utf-8")
    expected = hmac.new(secret, payload.encode("utf-8"), hashlib.sha256).hexdigest()
    if not hmac.compare_digest(expected, signature.lower()):
        raise ProtocolError("bad_signature", "HMAC mismatch")

    try:
        inner = json.loads(payload)
    except (ValueError, TypeError):
        raise ProtocolError("bad_json", "payload is not valid JSON")
    if not isinstance(inner, dict):
        raise ProtocolError("bad_json", "payload must be an object")
    return inner, payload


def _check_session_id(value):
    if not isinstance(value, str):
        raise ProtocolError("bad_session", "session_id must be a string")
    if not (MIN_SESSION_ID_LEN <= len(value) <= MAX_SESSION_ID_LEN):
        raise ProtocolError(
            "bad_session",
            "session_id length must be %d..%d" % (MIN_SESSION_ID_LEN, MAX_SESSION_ID_LEN),
        )
    if not value.isprintable():
        raise ProtocolError("bad_session", "session_id must be printable")
    return value


def validate_command(inner, device_number, brand=BRAND, model=None, schema=SCHEMA):
    """校验内层报文，返回归一化后的 command dict。

    返回字段：session_id / sequence / action / issued_at / expires_at /
              direction（move）/ state（state）/ speed
    """
    if not isinstance(inner, dict):
        raise ProtocolError("bad_json", "inner payload must be an object")

    if inner.get("schema") != schema:
        raise ProtocolError("bad_schema", "schema mismatch")
    if inner.get("brand") != brand:
        raise ProtocolError("bad_brand", "brand mismatch")
    if model is not None and inner.get("model") != model:
        raise ProtocolError("bad_model", "model mismatch")
    if inner.get("device_number") != device_number:
        raise ProtocolError("bad_device", "device_number mismatch")

    command = inner.get("command")
    if not isinstance(command, dict):
        raise ProtocolError("bad_command", "command must be an object")

    session_id = _check_session_id(command.get("session_id"))

    sequence = command.get("sequence")
    if isinstance(sequence, bool) or not isinstance(sequence, int):
        raise ProtocolError("bad_sequence", "sequence must be an integer")
    if sequence < 0 or sequence > MAX_SEQUENCE:
        raise ProtocolError("bad_sequence", "sequence out of range")

    action = command.get("action")
    if not isinstance(action, str) or action not in ACTIONS:
        raise ProtocolError("bad_action", "action must be one of %s" % (ACTIONS,))

    issued_at = parse_utc(command.get("issued_at"))
    expires_at = parse_utc(command.get("expires_at"))
    if expires_at < issued_at:
        raise ProtocolError("bad_time", "expires_at is earlier than issued_at")

    normalized = {
        "session_id": session_id,
        "sequence": sequence,
        "action": action,
        "issued_at": issued_at,
        "expires_at": expires_at,
        "direction": None,
        "state": None,
        "speed": command.get("speed"),
    }

    direction = command.get("direction")
    state = command.get("state")

    if action == ACTION_MOVE:
        if direction not in DIRECTIONS:
            raise ProtocolError("bad_direction", "move requires a valid direction")
        if state is not None:
            raise ProtocolError("bad_command", "move must not carry state")
        if normalized["speed"] != SPEED_DEFAULT:
            raise ProtocolError("bad_speed", 'move requires speed="default"')
        normalized["direction"] = direction
    elif action == ACTION_STATE:
        if state not in STATES:
            raise ProtocolError("bad_state", "state command requires a valid state")
        if direction is not None:
            raise ProtocolError("bad_command", "state must not carry direction")
        if normalized["speed"] not in (None, SPEED_DEFAULT):
            raise ProtocolError("bad_speed", 'state speed must be absent or "default"')
        normalized["state"] = state
    else:  # stop
        if direction is not None or state is not None:
            raise ProtocolError("bad_command", "stop must not carry direction/state")
        if normalized["speed"] not in (None, SPEED_DEFAULT):
            raise ProtocolError("bad_speed", 'stop speed must be absent or "default"')

    return normalized


def remaining_ttl(expires_at, ttl_seconds, now=None):
    """返回剩余可用秒数；<=0 表示已过期。

    规则：min(接收时间 + TTL, expires_at)，接收时间以 now 近似。
    """
    if now is None:
        now = datetime.datetime.now(datetime.timezone.utc)
    remaining = (expires_at - now).total_seconds()
    return min(float(ttl_seconds), remaining)


def evaluate_move(command, move_ttl, last_stop_issued_at=None, now=None):
    """move 指令放行判定（纯函数，桥与单测共用）。

    判定顺序：
      1. expires_at 已过期 -> 丢弃；
      2. issued_at 不晚于最近一次 stop -> 丢弃，防止松开后又被旧报文带起来。

    返回 (reason, remaining)：
      reason is None 表示放行，remaining 为看门狗剩余秒数；
      否则 reason ∈ {"expired", "after_stop"}。
    """
    remaining = remaining_ttl(command["expires_at"], move_ttl, now=now)
    if remaining <= 0.0:
        return "expired", 0.0
    if (
        last_stop_issued_at is not None
        and command["issued_at"] <= last_stop_issued_at
    ):
        return "after_stop", 0.0
    return None, remaining


def direction_to_twist(direction, speeds, boost_z=1.0):
    """平台方向 -> (linear.x, linear.y, angular.z)，单位 m/s、rad/s。"""
    forward = float(speeds["forward"])
    backward = float(speeds["backward"])
    strafe = float(speeds["strafe"])
    turn = float(speeds["turn"])

    table = {
        "forward": (forward, 0.0, 0.0),
        "backward": (-backward, 0.0, 0.0),
        "left": (0.0, strafe, 0.0),
        "right": (0.0, -strafe, 0.0),
        "turn_left": (0.0, 0.0, turn),
        "turn_right": (0.0, 0.0, -turn),
    }
    try:
        x, y, wz = table[direction]
    except KeyError:
        raise ProtocolError("bad_direction", "unknown direction: %r" % (direction,))
    return x, y, wz


def joy_pulse_for_state(state):
    """平台状态 -> (/joy_msg 字段, 连发条数)。

    为什么连发条数不同（厂商 joyCallback 的既有实现，见 docs/v1_plan.md §3.2）：
      - lb 用静态 lastSwitched 做沿检测，连续两条带 lb 的消息恰好翻转一次；
      - start / rb 每条消息都会触发并 sleep 1500ms（站立/蹲下动作），只能发一条。

    Mini Pi 上底座没有状态回执，这里只负责“按厂商语义发对脉冲”，
    不校验结果，也不重试（重发 start/rb 会把厂商的动作打断）。
    """
    fields = {"lt": -1.0, "rt": -1.0}
    if state == "stand":
        fields["start"] = 1.0
        return fields, 1
    if state == "crouch":
        fields["rb"] = 1.0
        return fields, 1
    if state in ("unlock", "lock"):
        fields["lb"] = 1.0
        return fields, 2
    raise ProtocolError("bad_state", "unknown state: %r" % (state,))


def mask_session(session_id):
    """日志里只保留首尾，避免把平台会话号完整打出去。"""
    if not session_id:
        return "<none>"
    if len(session_id) <= 8:
        return session_id[:2] + "***"
    return session_id[:4] + "..." + session_id[-2:]
