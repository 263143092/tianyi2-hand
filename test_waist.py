#!/usr/bin/env python3
"""腰部31号 - 逐级加力找最佳参数"""
import rclpy, time
from rclpy.node import Node
from bodyctrl_msgs.msg import CmdSetMotorPosition, SetMotorPosition, MotorStatusMsg

WAIST_ID = 31

class WaistTester(Node):
    def __init__(self):
        super().__init__("waist_test")
        self.pub = self.create_publisher(CmdSetMotorPosition, "/waist/cmd_pos", 10)
        self.pos = 0.0
        self.err = 0
        self.spd = 1.0; self.cur = 5.0  # 初始安全值
        self.create_subscription(MotorStatusMsg, "/waist/status", self.on_status, 10)
        self.create_timer(0.02, self.publish)

    def on_status(self, msg):
        for s in msg.status:
            if s.name == WAIST_ID:
                self.err = s.error
                self.pos = s.pos

    def publish(self):
        msg = CmdSetMotorPosition()
        c = SetMotorPosition()
        c.name = WAIST_ID; c.pos = float(self.pos)
        c.spd = self.spd; c.cur = self.cur
        msg.cmds.append(c)
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = WaistTester()
    time.sleep(0.5)
    rclpy.spin_once(node, timeout_sec=0.5)
    origin = node.pos
    print(f"起点: {origin:.4f} rad")

    # 逐级测试: (spd, cur, 步数)
    levels = [(2,9,5), (2,10,5), (2,12,5), (2,15,5)]
    current_pos = origin

    for spd, cur, steps in levels:
        if node.err != 0:
            print(f"❌ err={node.err} 请重启清error")
            break
        node.spd = float(spd); node.cur = float(cur)
        target = current_pos - 0.08  # 每级转0.08rad
        print(f"\n>>> spd={spd} cur={cur} → {target:.3f}")
        for i in range(steps):
            node.pos = current_pos - 0.08 * (i+1) / steps
            time.sleep(0.4)
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.err != 0:
                print(f"  ❌ spd={spd} cur={cur} 触发err={node.err}!")
                break
        if node.err == 0:
            print(f"  ✅ spd={spd} cur={cur} 完成")
            current_pos = node.pos
        else:
            break

    # 归零
    print(f"\n>>> 归零...")
    node.spd = 3.0; node.cur = 10.0
    node.pos = origin
    time.sleep(2.0)

    print(f"最终: {node.pos:.4f}, err={node.err}")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
