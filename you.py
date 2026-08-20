#!/usr/bin/env python3
"""
右臂遥操作 - 航模(大臂) + 2.4G手柄(腕部) 混合双控版 | by hppy
大臂21-24: /arm/cmd_pos 50Hz位置锁死 | 腕部25-27: /arm/cmd_vel 速度控制
"""

import rclpy, struct, os, threading, time
from rclpy.node import Node
from sensor_msgs.msg import Joy
from bodyctrl_msgs.msg import SbusData, CmdSetMotorPosition, SetMotorPosition, CmdSetMotorSpeed, SetMotorSpeed, MotorStatusMsg
from std_msgs.msg import Header

JOINTS = [21,22,23,24,25,26,27]
LIMIT_OFFSET = {21:0.6,22:0.5,23:0.45,24:0.5,25:0.45,26:0.5,27:0.5}
STEP = {21:0.012,22:0.012,23:0.012,24:0.015,25:0.025,26:0.025,27:0.03}
WRIST_SPEED = {25:8.0, 26:8.0, 27:8.0}  # rpm


class GamepadReader(threading.Thread):
    def __init__(self, device="/dev/input/js0"):
        super().__init__(daemon=True); self.device = device
        self.axes = [0.0]*8; self.buttons = [0]*16; self.running = True; self.start()

    def run(self):
        try:
            fd = os.open(self.device, os.O_RDONLY)
            while self.running:
                data = os.read(fd, 8)
                if len(data) != 8: continue
                _, val, kind, num = struct.unpack("IhBB", data)
                if kind & 0x80: continue
                if kind == 0x02 and num < 8: self.axes[num] = val / 32768.0
                elif kind == 0x01 and num < 16: self.buttons[num] = val
            os.close(fd)
        except Exception as e: print(f"手柄错误: {e}")

    def stop(self): self.running = False
    def get_state(self): return list(self.axes), list(self.buttons)


class ArmTeleopHybrid(Node):
    def __init__(self):
        super().__init__("you")
        self.h_mode = 19
        self.targets = {}; self.init_positions = {}; self.limits = {}
        self.ready = False; self.seen = set()
        self.gamepad = GamepadReader("/dev/input/js0")

        self.create_subscription(Joy, "/sbus_data", self.on_sbus_joy, 10)
        self.create_subscription(SbusData, "/sbus_data/event", self.on_sbus_event, 10)
        self.create_subscription(MotorStatusMsg, "/arm/status", self.on_status, 10)

        # 大臂: /arm/cmd_pos 50Hz位置锁死
        self.pos_pub = self.create_publisher(CmdSetMotorPosition, "/arm/cmd_pos", 10)
        # 腕部: /arm/cmd_vel 速度控制
        self.vel_pub = self.create_publisher(CmdSetMotorSpeed, "/arm/cmd_vel", 10)

        self.create_timer(0.02, self.publish_hold)   # 大臂位置广播
        self.create_timer(0.03, self.poll_gamepad)   # 手柄腕部
        self._lock_timer = self.create_timer(0.5, self._try_lock)
        self.get_logger().info("🤖 航模H下=大臂 | 手柄=腕部 | A=复位")

    def on_status(self, msg):
        if self.ready: return
        for s in msg.status:
            if s.name in JOINTS and s.name not in self.seen:
                self.seen.add(s.name); self.targets[s.name] = s.pos

    def _try_lock(self):
        if len(self.seen) < 7:
            if self._lock_timer: self._lock_timer.cancel()
            self._lock_timer = self.create_timer(0.3, self._try_lock); return
        if self._lock_timer: self._lock_timer.cancel(); self._lock_timer = None
        self.init_positions = dict(self.targets)
        for jid in JOINTS:
            c = self.init_positions[jid]; o = LIMIT_OFFSET[jid]
            self.limits[jid] = (c - o, c + o)
        self.ready = True
        self.get_logger().info("✅ 就绪!")

    def on_sbus_event(self, msg: SbusData):
        if msg.key_event_new == 0 and msg.key_event_old == 0: return
        new = msg.key_event_new
        if new in (18,19,20): self.h_mode = new
        if new == SbusData.KEY_D_DOWN and self.ready:
            self.targets = dict(self.init_positions)
            self.get_logger().info("🔙 复位")

    def on_sbus_joy(self, msg: Joy):
        if not self.ready or self.h_mode != 20: return
        a = list(msg.axes); dz = 0.15
        if len(a)>2 and abs(a[2])>dz: self.targets[21] -= a[2]*STEP[21]
        if len(a)>3 and abs(a[3])>dz: self.targets[22] += a[3]*STEP[22]
        if len(a)>1 and abs(a[1])>dz: self.targets[24] -= a[1]*STEP[24]
        if len(a)>0 and abs(a[0])>dz: self.targets[23] += a[0]*STEP[23]
        self._clamp()

    _gp_log = 0.0
    def poll_gamepad(self):
        if not self.ready: return
        a, b = self.gamepad.get_state(); dz = 0.15
        now = time.time()
        if now - self._gp_log > 1.0:
            self._gp_log = now
            self.get_logger().info(f"🎮 {[round(x,2) for x in a[:6]]}")

        v = {}
        # 右Y(axes[4]) → 腕俯仰26 速度
        if abs(a[4]) > dz: v[26] = -a[4] * WRIST_SPEED[26]
        # 右X(axes[3]) → 腕偏航25 速度
        if abs(a[3]) > dz: v[25] = a[3] * WRIST_SPEED[25]
        # 左X(axes[0]) → 腕翻滚27 速度
        if abs(a[0]) > dz: v[27] = a[0] * WRIST_SPEED[27]
        # A键 → 复位
        if b[0]: self.targets = dict(self.init_positions); self.get_logger().info("🔙 复位")

        if v:
            msg = CmdSetMotorSpeed()
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
            for jid, vel in v.items():
                c = SetMotorSpeed(); c.name = jid; c.spd = float(vel); c.cur = 2.0
                msg.cmds.append(c)
            self.vel_pub.publish(msg)
        self._clamp()

    def _clamp(self):
        for jid in JOINTS:
            if jid in self.limits:
                lo, hi = self.limits[jid]; self.targets[jid] = max(lo, min(hi, self.targets[jid]))

    def publish_hold(self):
        """50Hz 广播大臂21-24位置，防重力垂落"""
        if not self.ready: return
        msg = CmdSetMotorPosition()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        for jid in [21,22,23,24]:
            if jid in self.targets:
                c = SetMotorPosition()
                c.name = jid; c.pos = float(self.targets[jid]); c.spd = 20.0; c.cur = 5.0
                msg.cmds.append(c)
        if msg.cmds: self.pos_pub.publish(msg)


def main():
    rclpy.init(); n = ArmTeleopHybrid()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.gamepad.stop(); n.destroy_node(); rclpy.ok() and rclpy.shutdown()

if __name__ == "__main__": main()
