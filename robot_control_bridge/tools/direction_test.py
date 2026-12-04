#!/usr/bin/env python3
"""短距离方向测试：解锁进入 walking，然后逐个方向发一小段速度。

Mini Pi 版：没有 /sim2real_state_info，运行态只能看 /fsm_state。
  fsm 5/6/7 = TRAJ_SINGLE / TRAJ_MULTI / TRAJ_SERIES，即行走策略在跑（协议里映射为 running）。

安全约束：
- 只在 fsm ∈ {5,6,7} 时发速度；否则立即停止并退出。
- 每个方向默认 0.6 秒，之后回零。
- 所有输出都经过 cmd_vel_mux（/cmd_vel_web、/joy_msg_web），不直接写 /cmd_vel。

用法：
    python3 tools/direction_test.py --duration 0.6
"""
from __future__ import print_function

import argparse
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from sim2real_msg.msg import Joy
from std_msgs.msg import Int32

# protocol.FSM_EXECUTING_STATES 的键：5/6/7 都算“在动”
EXECUTING = (5, 6, 7)


class DirectionTest(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.fsm = None
        self.fsm_pub = rospy.Subscriber("/fsm_state", Int32, self._on_fsm, queue_size=1)
        self.cmd_pub = rospy.Publisher("/cmd_vel_web", Twist, queue_size=10)
        self.joy_pub = rospy.Publisher("/joy_msg_web", Joy, queue_size=10)

    def _on_fsm(self, message):
        with self.lock:
            self.fsm = message.data

    def current(self):
        with self.lock:
            return self.fsm

    def running(self):
        return self.current() in EXECUTING

    def wait_running(self, timeout):
        deadline = time.time() + timeout
        while time.time() < deadline and not rospy.is_shutdown():
            if self.running():
                return True
            time.sleep(0.05)
        return False

    def joy_pulse(self, **fields):
        message = Joy()
        for key, value in fields.items():
            setattr(message, key, float(value))
        self.joy_pub.publish(message)
        time.sleep(0.08)

    def unlock(self):
        # LT+RT+LB，两条：静态标志导致的"隔一条翻转"决定必须发两条
        for _ in range(2):
            self.joy_pulse(lt=-1.0, rt=-1.0, lb=1.0)
        if self.wait_running(3.0):
            print("unlock ok, fsm=%r" % (self.current(),), flush=True)
            return True
        print("unlock failed, fsm=%r" % (self.current(),), flush=True)
        return False

    def twist(self, x, y, wz):
        message = Twist()
        message.linear.x = x
        message.linear.y = y
        message.linear.z = 1.0
        message.angular.z = wz
        return message

    def run_direction(self, name, x, y, wz, duration):
        if not self.running():
            print("%-10s SKIP: fsm=%r (need 5/6/7)" % (name, self.current()), flush=True)
            return False
        message = self.twist(x, y, wz)
        zero = self.twist(0.0, 0.0, 0.0)
        deadline = time.time() + duration
        while time.time() < deadline and not rospy.is_shutdown():
            self.cmd_pub.publish(message)
            time.sleep(0.05)
        for _ in range(6):
            self.cmd_pub.publish(zero)
            time.sleep(0.05)
        print(
            "%-10s sent x=%.2f y=%.2f wz=%.2f for %.2fs, fsm=%r"
            % (name, x, y, wz, duration, self.current()),
            flush=True,
        )
        time.sleep(1.0)
        return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=0.6)
    parser.add_argument("--skip-unlock", action="store_true")
    args = parser.parse_args()

    rospy.init_node("direction_test", anonymous=True)
    test = DirectionTest()
    time.sleep(1.0)
    print("initial fsm=%r" % (test.current(),), flush=True)

    if not args.skip_unlock and not test.running():
        if not test.unlock():
            return 1

    cases = [
        ("backward", -0.25, 0.0, 0.0),
        ("left", 0.0, 0.20, 0.0),
        ("right", 0.0, -0.20, 0.0),
        ("turn_left", 0.0, 0.0, 0.60),
        ("turn_right", 0.0, 0.0, -0.60),
    ]
    for name, x, y, wz in cases:
        if rospy.is_shutdown():
            break
        if not test.run_direction(name, x, y, wz, args.duration):
            break

    for _ in range(8):
        test.cmd_pub.publish(test.twist(0.0, 0.0, 0.0))
        time.sleep(0.05)
    print("done, final fsm=%r" % (test.current(),), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
