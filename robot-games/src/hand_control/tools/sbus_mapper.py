"""SBUS 通道测绘器(天轶2):把遥控器每个控件映射到通道号。

用法(机器人 x86 上):
  source data/param/ros2_setup.bash && source ~/ros2ws/install/setup.bash
  python3 ~/hand_pkgs/sbus_mapper.py [秒数]

输出:
  INIT   上电初始各通道值
  AXES   某模拟通道变化超阈值(chN:旧->新)
  EVENT  按键/拨挡事件(A/B/C/D 按下抬起,E/F 上中下,G/H 左中右)
  HAND   灵巧手 position 变化(判断遥控器是否已在驱动手)
"""

import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy, JointState
from bodyctrl_msgs.msg import SbusData

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 150.0
THRESH = 0.08          # 模拟通道变化阈值
HAND_THRESH = 0.05     # 手指 position 变化阈值
MIN_INTERVAL = 0.3     # 同类输出的最小间隔(秒),防刷屏

KEY_NAMES = {
    0: "NONE",
    1: "A_UP", 2: "A_DOWN", 3: "B_UP", 4: "B_DOWN",
    5: "C_UP", 6: "C_DOWN", 7: "D_UP", 8: "D_DOWN",
    9: "E_UP", 10: "E_MID", 11: "E_DOWN",
    12: "F_UP", 13: "F_MID", 14: "F_DOWN",
    15: "G_LEFT", 16: "G_MID", 17: "G_RIGHT",
    18: "H_LEFT", 19: "H_MID", 20: "H_RIGHT",
}


class Mapper(Node):
    def __init__(self):
        super().__init__("sbus_mapper")
        self.t0 = time.monotonic()
        self.last_axes = None
        self.last_hand = {"left": None, "right": None}
        self.last_print = {}
        self.create_subscription(Joy, "/sbus_data", self.on_joy, 10)
        self.create_subscription(SbusData, "/sbus_data/event", self.on_event, 10)
        for side in ("left", "right"):
            self.create_subscription(
                JointState, f"/inspire_hand/state/{side}_hand",
                lambda m, s=side: self.on_hand(s, m), 10)

    def ts(self):
        return time.monotonic() - self.t0

    def _throttled(self, key: str) -> bool:
        now = time.monotonic()
        if now - self.last_print.get(key, 0) < MIN_INTERVAL:
            return True
        self.last_print[key] = now
        return False

    def on_joy(self, msg: Joy):
        a = list(msg.axes)
        if self.last_axes is None:
            self.last_axes = a
            print(f"[{self.ts():6.1f}] INIT " + " ".join(f"ch{i}:{v:+.2f}" for i, v in enumerate(a)), flush=True)
            return
        changed = [(i, o, v) for i, (o, v) in enumerate(zip(self.last_axes, a)) if abs(v - o) > THRESH]
        if changed:
            self.last_axes = a
            if self._throttled("axes"):
                print(f"[{self.ts():6.1f}] AXES " + "  ".join(f"ch{i}:{o:+.2f}->{v:+.2f}" for i, o, v in changed), flush=True)

    def on_event(self, msg: SbusData):
        if msg.key_event_new == 0 and msg.key_event_old == 0:
            return  # 心跳帧(NONE->NONE 高频刷屏),过滤
        n = KEY_NAMES.get(msg.key_event_new, str(msg.key_event_new))
        o = KEY_NAMES.get(msg.key_event_old, str(msg.key_event_old))
        print(f"[{self.ts():6.1f}] EVENT {o} -> {n}", flush=True)

    def on_hand(self, side: str, msg: JointState):
        pos = list(msg.position)
        last = self.last_hand[side]
        self.last_hand[side] = pos
        if last is None or len(last) != len(pos):
            return
        changed = [(i, o, v) for i, (o, v) in enumerate(zip(last, pos)) if abs(v - o) > HAND_THRESH]
        if changed and self._throttled(f"hand_{side}"):
            print(f"[{self.ts():6.1f}] HAND_{side.upper()} " + "  ".join(
                f"指{i + 1}:{o:.2f}->{v:.2f}" for i, o, v in changed), flush=True)


def main():
    rclpy.init()
    node = Mapper()
    end = time.monotonic() + DUR
    print(f"测绘开始,时长 {DUR:.0f}s。请按指引逐项操作遥控器。", flush=True)
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    print("DONE", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
