#!/usr/bin/env python3
"""
左臂抓取数据采集 - 航模遥控 + 2.4G手柄录制关节轨迹
右臂锁定 | 左臂+左手自由操作 | X键开始/停止录制
"""

import rclpy, struct, os, threading, time, numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Joy, JointState
from bodyctrl_msgs.msg import SbusData, CmdSetMotorPosition, SetMotorPosition, CmdSetMotorSpeed, SetMotorSpeed, MotorStatusMsg
from std_msgs.msg import Header

# 右臂锁定位置（自然下垂）
RIGHT_HOME = {21:0.0,22:-0.109,23:0.0,24:-0.167,25:0.0,26:0.0,27:0.0}

LEFT_JOINTS = [11,12,13,14,15,16,17]
STEP = {11:0.012,12:0.012,13:0.012,14:0.015,15:0.025,16:0.025,17:0.03}
WRIST_SPEED = {15:8.0,16:8.0,17:8.0}
FINGERS = ["1","2","3","4","5","6"]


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


class DataRecorder(Node):
    def __init__(self):
        super().__init__("record_left")
        self.h_mode = 19
        self.l_targets = {}; self.l_init = {}; self.limits = {}
        self.ready = False; self.seen = set()
        self.gamepad = GamepadReader("/dev/input/js0")
        self._btn_prev = [0]*16

        # 录制状态
        self.recording = False
        self.episode = []
        self.episode_count = 0

        # 左手状态
        self.l_hand_pos = {k:1.0 for k in FINGERS}

        self.create_subscription(Joy, "/sbus_data", self.on_sbus_joy, 10)
        self.create_subscription(SbusData, "/sbus_data/event", self.on_sbus_event, 10)
        self.create_subscription(MotorStatusMsg, "/arm/status", self.on_status, 10)
        self.create_subscription(JointState, "/inspire_hand/state/left_hand", self.on_hand, 10)

        self.pos_pub = self.create_publisher(CmdSetMotorPosition, "/arm/cmd_pos", 10)
        self.vel_pub = self.create_publisher(CmdSetMotorSpeed, "/arm/cmd_vel", 10)
        self.hand_pub = self.create_publisher(JointState, "/inspire_hand/ctrl/left_hand", 10)

        self.create_timer(0.02, self.publish_all)
        self.create_timer(0.03, self.poll_gamepad)
        self.create_timer(0.05, self.record_tick)  # 20Hz 录制
        self._lock_timer = self.create_timer(0.5, self._try_lock)
        self.get_logger().info("🎬 数据采集 X=录制开关 航模H下=左臂 手柄=左腕")

    def on_status(self, msg):
        if self.ready: return
        for s in msg.status:
            if 11 <= s.name <= 17 and s.name not in self.seen:
                self.seen.add(s.name); self.l_targets[s.name] = s.pos
            if 21 <= s.name <= 24 and s.name not in self.seen:
                self.seen.add(s.name)

    def on_hand(self, msg):
        for i, name in enumerate(msg.name):
            if name in FINGERS and i < len(msg.position):
                self.l_hand_pos[name] = msg.position[i]

    def _try_lock(self):
        if len(self.seen) < 8:
            if self._lock_timer: self._lock_timer.cancel()
            self._lock_timer = self.create_timer(0.3, self._try_lock); return
        if self._lock_timer: self._lock_timer.cancel(); self._lock_timer = None
        self.l_init = dict(self.l_targets)
        for jid in LEFT_JOINTS:
            c = self.l_targets.get(jid, 0.0); o = 0.6
            self.limits[jid] = (c - o, c + o)
        self.ready = True
        self.get_logger().info("✅ 就绪 X=录制 A=停止并保存")

    def on_sbus_event(self, msg: SbusData):
        if msg.key_event_new == 0 and msg.key_event_old == 0: return
        new = msg.key_event_new
        if new in (18,19,20): self.h_mode = new
        if new == SbusData.KEY_D_DOWN and self.ready:
            self.l_targets = dict(self.l_init)
            self.get_logger().info("🔙 左臂复位")

    def on_sbus_joy(self, msg: Joy):
        if not self.ready or self.h_mode != 20: return
        a = list(msg.axes); dz = 0.15
        if len(a)>2 and abs(a[2])>dz: self.l_targets[11] -= a[2]*STEP[11]
        if len(a)>3 and abs(a[3])>dz: self.l_targets[12] += a[3]*STEP[12]
        if len(a)>1 and abs(a[1])>dz: self.l_targets[14] -= a[1]*STEP[14]
        if len(a)>0 and abs(a[0])>dz: self.l_targets[13] += a[0]*STEP[13]
        self._clamp()

    _gp_log = 0.0
    def poll_gamepad(self):
        if not self.ready: return
        a, b = self.gamepad.get_state(); dz = 0.15

        # 录制开关: X键(btn[3])
        for i in range(min(8, len(b))):
            if b[i] and not self._btn_prev[i]:
                if i == 3:
                    self.recording = not self.recording
                    if self.recording:
                        self.episode = []
                        self.get_logger().info("🔴 开始录制...")
                    else:
                        self._save_episode()
                elif i == 0 and self.recording:
                    self.recording = False
                    self._save_episode()
        self._btn_prev = list(b[:8])

        # 腕部速度控制
        v = {}
        if abs(a[4]) > dz: v[16] = -a[4] * WRIST_SPEED[16]
        if abs(a[3]) > dz: v[15] = a[3] * WRIST_SPEED[15]
        if abs(a[0]) > dz: v[17] = a[0] * WRIST_SPEED[17]
        if v:
            msg = CmdSetMotorSpeed()
            msg.header = Header(); msg.header.stamp = self.get_clock().now().to_msg()
            for jid, vel in v.items():
                c = SetMotorSpeed(); c.name = jid; c.spd = float(vel); c.cur = 2.0
                msg.cmds.append(c)
            self.vel_pub.publish(msg)
        self._clamp()

    def record_tick(self):
        """20Hz 录制一帧"""
        if not self.recording or not self.ready: return
        frame = {}
        for jid in LEFT_JOINTS:
            frame[f"arm_{jid}"] = self.l_targets.get(jid, 0.0)
        for f in FINGERS:
            frame[f"hand_{f}"] = self.l_hand_pos.get(f, 1.0)
        self.episode.append(frame)

    def _save_episode(self):
        if len(self.episode) < 10:
            self.get_logger().warn("⚠️ 录制太短，丢弃")
            return
        self.episode_count += 1
        fname = f"/home/ubuntu/hand_pkgs/episode_{self.episode_count:03d}.npz"
        data = {k: np.array([fr[k] for fr in self.episode], dtype=np.float32)
                for k in self.episode[0]}
        np.savez(fname, frames=len(self.episode), hz=20, **data)
        self.get_logger().info(f"💾 已保存: {fname} ({len(self.episode)}帧)")
        self.episode = []

    def _clamp(self):
        for jid in LEFT_JOINTS:
            if jid in self.limits:
                lo, hi = self.limits[jid]; self.l_targets[jid] = max(lo, min(hi, self.l_targets[jid]))

    def publish_all(self):
        if not self.ready: return
        # 右臂锁定 + 左臂位置
        msg = CmdSetMotorPosition()
        msg.header = Header(); msg.header.stamp = self.get_clock().now().to_msg()
        # 左臂
        for jid in LEFT_JOINTS:
            if jid in self.l_targets:
                c = SetMotorPosition(); c.name = jid; c.pos = float(self.l_targets[jid])
                c.spd = 20.0; c.cur = 5.0; msg.cmds.append(c)
        # 右臂锁定
        for jid, pos in RIGHT_HOME.items():
            c = SetMotorPosition(); c.name = jid; c.pos = float(pos)
            c.spd = 20.0; c.cur = 5.0; msg.cmds.append(c)
        if msg.cmds: self.pos_pub.publish(msg)


def main():
    rclpy.init(); n = DataRecorder()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.gamepad.stop(); n.destroy_node(); rclpy.ok() and rclpy.shutdown()

if __name__ == "__main__": main()
