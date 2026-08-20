"""检查手臂状态 - 部署到机器人运行"""
import rclpy, time
from bodyctrl_msgs.msg import MotorStatusMsg

rclpy.init()
node = rclpy.create_node("check")
msgs = []

def cb(m):
    msgs.append(m)

sub = node.create_subscription(MotorStatusMsg, "/arm/status", cb, 10)
start = time.time()
while len(msgs) < 3 and time.time() - start < 3:
    rclpy.spin_once(node, timeout_sec=0.1)

for m in msgs:
    for s in m.status:
        if s.name >= 21:
            print(f"关节{s.name}: pos={s.pos:.4f} rad, spd={s.speed:.4f}, cur={s.current:.3f}A")

node.destroy_node()
rclpy.shutdown()
