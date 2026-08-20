#!/usr/bin/env python3
"""
H 下拨 → 大臂+肘（速度控制）
E 下拨 → 腕部（速度控制）
松摇杆 = 停
"""

import rclpy, subprocess, time
from rclpy.node import Node
from sensor_msgs.msg import Joy
from bodyctrl_msgs.msg import SbusData, CmdSetMotorSpeed, SetMotorSpeed, MotorStatusMsg
from std_msgs.msg import Header

# 每关节独立最大转速 (rpm)
MAX_SPEED = {
    21: 4.0,   # 肩俯仰
    22: 4.0,   # 肩翻滚
    23: 4.0,   # 肩偏航
    24: 3.0,   # 肘
    25: 6.0,   # 腕偏航
    26: 6.0,   # 腕俯仰
    27: 6.0,   # 腕翻滚
}


class ArmTeleop(Node):
    def __init__(self):
        super().__init__("arm_teleop")
        self.h_mode = 19  # MID
        self.e_mode = 10  # MID
        self.ready = False
        self.seen = set()

        self.create_subscription(Joy, "/sbus_data", self.on_joy, 10)
        self.create_subscription(SbusData, "/sbus_data/event", self.on_event, 10)
        self.create_subscription(MotorStatusMsg, "/arm/status", self.on_status, 10)
        self.pub = self.create_publisher(CmdSetMotorSpeed, "/arm/cmd_vel", 10)
        self.get_logger().info("🤖 H下=大臂+肘 E下=腕部")

    def on_status(self, msg):
        if self.ready: return
        for s in msg.status:
            if s.name in [21,22,23,24,25,26,27]:
                self.seen.add(s.name)
        if len(self.seen) >= 7:
            self.ready = True
            self.get_logger().info("✅ 就绪")

    def on_event(self, msg: SbusData):
        if msg.key_event_new == 0 and msg.key_event_old == 0: return
        new = msg.key_event_new
        if new in (18,19,20):
            self.h_mode = new
            if new != 20: self.send_zero()
            self.get_logger().info({18:"H上",19:"H中",20:"🦾H下→大臂+肘"}.get(new,str(new)))
        if new in (9,10,11):
            self.e_mode = new
            if new != 11: self.send_zero()
            self.get_logger().info({9:"E上",10:"E中",11:"🖐️E下→腕部"}.get(new,str(new)))

    def on_joy(self, msg: Joy):
        if not self.ready: return
        a = list(msg.axes)
        dz = 0.15

        # ── H 下：大臂+肘 ──
        if self.h_mode == 20:
            # 左↑↓→肩俯仰21（上下对称）
            v21 = -a[2]*MAX_SPEED[21] if len(a)>2 and abs(a[2])>dz else 0.0
            # 左←→→肩翻滚22（左右对称）
            v22 =  a[3]*MAX_SPEED[22] if len(a)>3 and abs(a[3])>dz else 0.0
            # 右↑↓→肘24
            v24 = -a[1]*MAX_SPEED[24] if len(a)>1 and abs(a[1])>dz else 0.0
            # 右←→→肩偏航23
            v23 =  a[0]*MAX_SPEED[23] if len(a)>0 and abs(a[0])>dz else 0.0
            self.send_vel({21:v21,22:v22,23:v23,24:v24})

        # ── E 下：腕部 ──
        elif self.e_mode == 11:
            # 左↑↓→腕俯仰26
            v26 = -a[2]*MAX_SPEED[26] if len(a)>2 and abs(a[2])>dz else 0.0
            # 左←→→腕偏航25
            v25 =  a[3]*MAX_SPEED[25] if len(a)>3 and abs(a[3])>dz else 0.0
            # 右↑↓→腕翻滚27
            v27 = -a[1]*MAX_SPEED[27] if len(a)>1 and abs(a[1])>dz else 0.0
            # 右←→→腕偏航25（补）
            v25b = a[0]*MAX_SPEED[25] if len(a)>0 and abs(a[0])>dz else 0.0
            self.send_vel({25:v25+v25b, 26:v26, 27:v27})

    def send_vel(self, velocities: dict):
        msg = CmdSetMotorSpeed()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        for jid, vel in velocities.items():
            c = SetMotorSpeed()
            c.name = jid; c.spd = float(vel); c.cur = 2.0
            msg.cmds.append(c)
        if msg.cmds:
            self.pub.publish(msg)

    def send_zero(self):
        self.send_vel({21:0,22:0,23:0,24:0,25:0,26:0,27:0})


def main():
    rclpy.init(); n = ArmTeleop()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.ok() and rclpy.shutdown()

if __name__ == "__main__": main()
