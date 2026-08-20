#!/usr/bin/env python3
"""检查并控制灵巧手"""
import subprocess, sys

def robot_ssh(cmd):
    """在 x86 上执行命令"""
    env = {
        "SSH_ASKPASS": "/tmp/askpass-x86.sh",
        "SSH_ASKPASS_REQUIRE": "force",
        "DISPLAY": ":0"
    }
    result = subprocess.run([
        "ssh", "-o", "StrictHostKeyChecking=no",
        "-o", "PreferredAuthentications=password",
        "-o", "PubkeyAuthentication=no",
        "ubuntu@192.168.3.192", cmd
    ], capture_output=True, text=True, timeout=30, env=env)
    return result.stdout, result.stderr, result.returncode

# 1. 检查 hand_control 部署
print("=== 检查 hand_control ===")
o, e, rc = robot_ssh("ls /home/ubuntu/hand_pkgs/ 2>/dev/null; ls /home/ubuntu/hand_pkgs/hand_control/ 2>/dev/null")
print(o)
if e: print("STDERR:", e)

# 2. 尝试用 service 控制手 - 张开
print("\n=== 设速度 0.3 然后张开手 ===")
script = """
source /home/ubuntu/data/param/ros2_setup.bash
source /home/ubuntu/ros2ws/install/setup.bash
export PYTHONPATH=/home/ubuntu/hand_pkgs:$PYTHONPATH

python3 -c "
from hand_control import InspireHand
import time
hand = InspireHand('right')
hand.set_speed(0.3)
time.sleep(0.2)
# 张开：position=1.0 全开
hand.set_all(1.0)
time.sleep(0.5)
# 握紧：position=0.0 全握
hand.set_all(0.0)
time.sleep(0.5)
# 再张开
hand.set_all(1.0)
print('done')
"
"""
o, e, rc = robot_ssh(script)
print(o)
if e: print("STDERR:", e)
