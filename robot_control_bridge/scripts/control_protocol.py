#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""wondermeet.control.v1 纯协议工具。

本模块刻意不依赖 ROS / MQTT，便于单元测试：
  - 外层信封验签（HMAC-SHA256 over payload 原始 UTF-8 字节）
  - 内层字段校验（schema / brand / model / device_number / command）
  - TTL 计算（min(接收时间+TTL, expires_at)）
  - 平台动作 -> Twist / Joy 脉冲的映射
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
ACTION_ACTION = "action"
ACTIONS = (ACTION_MOVE, ACTION_STATE, ACTION_STOP, ACTION_ACTION)

# 平台侧动作白名单（对应 capabilities.actions）。新增动作时这里和
# control_bridge 的 run_action 分派表必须一起改；未知 action_id 一律丢弃并告警。
ACTION_IDS = ("dance-1",)
ACTION_LABELS = {"dance-1": "跳舞1"}
# 平台下发的动作 TTL：issued_at 与 expires_at 相差 10s（见需求 6.2），
# 桥上再按本值兜底一次 min(TTL, expires_at)。
ACTION_TTL_S = 10.0

DIRECTIONS = (
    "forward",
    "backward",
    "left",
    "right",
    "turn_left",
    "turn_right",
)

# ---- 群控（2026-12-04 左转/右转施工）----
# 平台群控每次按住刷新都会新建会话，session_id 形如 "group-<随机串>"，
# sequence 每批从 1 开始；群控不建立租约，运动只由短 TTL 的 move 维持。
GROUP_SESSION_PREFIX = "group-"
GROUP_DIRECTIONS = ("turn_left", "turn_right")


def is_group_session(session_id):
    """session_id 是否属于群控批次（"group-" 前缀）。"""
    return str(session_id or "").startswith(GROUP_SESSION_PREFIX)


def is_group_direction(direction):
    return direction in GROUP_DIRECTIONS


STATES = ("stand", "unlock", "lock", "crouch")

SPEED_DEFAULT = "default"
EMERGENCY_SESSION = "emergency-stop"

MAX_ENVELOPE_BYTES = 16 * 1024
MAX_SESSION_ID_LEN = 64
MIN_SESSION_ID_LEN = 8
MAX_SEQUENCE = 2 ** 31 - 1

# 站在地上但未使能行走的两种状态都算“已站立”
STANDING_STATES = frozenset(("standing", "standby"))
SITTING_STATES = frozenset(("sitting", "lie down", "lying"))

# ---- /fsm_state（std_msgs/Int32）兜底 ----
# 厂商的 /sim2real_state_info 只在状态切换时发布一次，没有 latch：
# 控制桥如果在那次切换之后才启动，就永远收不到状态，于是 move/action 全被
# 门控拒掉（日志 "robot state=None (need running)"）。/fsm_state 是节流/重复
# 发布的模式机，可以拿来做兜底。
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

# 只有“正在执行行走策略”的三个模式才视为 running（/cmd_vel 在这些模式下生效）。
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


def _require_str(container, key, code, label):
    value = container.get(key)
    if not isinstance(value, str):
        raise ProtocolError(code, "%s must be a string" % label)
    return value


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
              direction（move）/ state（state）/ action_id（action）/ speed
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
        "action_id": None,
        "speed": command.get("speed"),
    }

    direction = command.get("direction")
    state = command.get("state")
    action_id = command.get("action_id")

    if action != ACTION_ACTION and action_id is not None:
        raise ProtocolError("bad_command", "%s must not carry action_id" % action)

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
    elif action == ACTION_ACTION:
        if direction is not None or state is not None:
            raise ProtocolError("bad_command", "action must not carry direction/state")
        if not isinstance(action_id, str) or action_id not in ACTION_IDS:
            raise ProtocolError(
                "bad_action_id", "unsupported action_id: %r" % (action_id,)
            )
        if normalized["speed"] not in (None, SPEED_DEFAULT):
            raise ProtocolError("bad_speed", 'action speed must be absent or "default"')
        normalized["action_id"] = action_id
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


def evaluate_move(command, move_ttl, last_stop_issued_at=None,
                  turn_only_group=True, now=None):
    """move 指令放行判定（纯函数，桥与单测共用）。

    判定顺序取 docs/2026-12-04.md §2.3：
      1. 群控会话（group-）只允许原地转向；单机接管（web- 会话）不受限；
      2. expires_at 已过期 -> 丢弃；
      3. issued_at 不晚于最近一次 stop -> 丢弃，防止松开后又被旧报文带起来。

    返回 (reason, remaining)：
      reason is None 表示放行，remaining 为看门狗剩余秒数；
      否则 reason ∈ {"group_direction", "expired", "after_stop"}。
    """
    if (
        turn_only_group
        and is_group_session(command["session_id"])
        and not is_group_direction(command["direction"])
    ):
        return "group_direction", 0.0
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
      - start / rb 每条消息都会触发并 sleep 1500ms，只能发一条。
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


def expected_state_strings(state):
    """动作完成后 /sim2real_state_info.state 的可接受取值。"""
    if state == "stand":
        return frozenset(("standing", "standby"))
    if state == "crouch":
        return SITTING_STATES
    if state == "unlock":
        return frozenset(("running",))
    if state == "lock":
        return frozenset(("standing", "standby"))
    raise ProtocolError("bad_state", "unknown state: %r" % (state,))


# --------------------------------------------------------------------- 动作
# dance-1 = 厂商内置动作 byd_bb（remark: "fantastic baby"），
# 触发语义反汇编自 sim2real_master_node::DefaultControllerNode::joyCallback
# （详见 docs/dance1.md §1，结论与现场配置 custom_action.yaml 一致）：
#   - lt 按下 <=> lt < -0.5；rt 同理 <-0.5
#   - dpu 按下 <=> dpad_vertical == +1.0；dpl/dpr/dpd 分别是 +1/-1/-1
#   - 按下集合拼成的键串必须与配置 key "lt+rt+dpu" 完全相等，
#     多按任何其他键（a/b/x/y/lb/rb/back/start/center/L/R）都不匹配。
COMBO_PRESS_NEG = -0.5
COMBO_DPAD_UP = 1.0
COMBO_DPAD_HORIZONTAL = "dpad_horizontal"
COMBO_OTHER_FIELDS = (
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


def dance1_joy_fields():
    """dance-1 注入到 /joy_msg_web 的字段（其余字段保持 0.0）。

    只发一条即可：厂商 joyCallback 命中后会把内部 Joy 缓存 reset，
    连发多条只会刷出 "already looping, ignoring" 日志。
    """
    return {"lt": -1.0, "rt": -1.0, "dpad_vertical": COMBO_DPAD_UP}


def is_dance_combo(joy, threshold=0.5, dpad_eps=0.1):
    """一条 sim2real_msg/Joy 是否命中 lt+rt+dpu（与厂商判定等价）。

    threshold 用 0.5：扳机按住时字段为 -1.0，按键为 1.0，
    十字键为 ±1.0，正常回中为 0.0，留足够余量。
    """
    def value(name):
        return float(getattr(joy, name, 0.0))

    if value("lt") > -threshold or value("rt") > -threshold:
        return False
    if abs(value("dpad_vertical") - COMBO_DPAD_UP) > dpad_eps:
        return False
    if abs(value(COMBO_DPAD_HORIZONTAL)) > threshold:
        return False
    for name in COMBO_OTHER_FIELDS:
        if abs(value(name)) > threshold:
            return False
    return True


def action_ttl(expires_at, issued_at=None, ttl_seconds=ACTION_TTL_S, now=None):
    """动作 TTL：min(ACTION_TTL_S, expires_at - now)，issued_at 只用于日志。"""
    return remaining_ttl(expires_at, ttl_seconds, now=now)


# ---- 舞毕判定（/sim2real_state_info 状态切换）----
# 厂商 byd_bb（policy_change_config）的实测序列见 docs/dance1.md §10.3：
#   running(amp) -> running(lr) -> pre policy change(lr)
#   -> running(byd_bb) -> [跳舞] -> post policy change(byd_bb)
#   -> post policy change(amp) -> running(amp)
WALK_STATES = frozenset(("running", "standing", "standby"))
DANCE_END_STATE = "post policy change"


def dance_end_signal(entries, base_seq, vendor_policy):
    """从 state_info 历史判断舞是否真的结束，返回信号名或 None。

    entries: [(seq, state, policy), ...]，按到达顺序；只看 seq > base_seq。
    vendor_policy: 动作自己的策略名（byd_bb）。厂商先报动作策略、再报
      post policy change / 切回其它策略，才认为舞毕；这样既不会把开场
      的 pre policy change 当结束，也不会吃上一条动作残留的收尾消息。
    """
    dance_started = False
    for seq, state, policy in entries:
        if seq <= base_seq:
            continue
        if state == DANCE_END_STATE:
            return "post_policy_change"
        if vendor_policy and policy == vendor_policy:
            dance_started = True
            continue
        if not policy:
            # 厂商没给 policy 时退回"离开走路态后又回到走路态"判断
            if state not in WALK_STATES:
                dance_started = True
            elif dance_started:
                return "back_to_walk:%s" % (state,)
            continue
        if dance_started and policy != vendor_policy:
            return "policy_back:%s" % (policy,)
    return None


def mask_session(session_id):
    """日志里只保留首尾，避免把平台会话号完整打出去。"""
    if not session_id:
        return "<none>"
    if len(session_id) <= 8:
        return session_id[:2] + "***"
    return session_id[:4] + "..." + session_id[-2:]
