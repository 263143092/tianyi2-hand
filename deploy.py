"""部署 teleop + 抓取脚本到机器人

凭据通过环境变量提供，不要写进代码：
  ROBOT_IP              机器人 IP（默认 192.168.3.192）
  ROBOT_SUDO_PASSWORD   机器人 sudo 密码（不设置则跳过需要 sudo 的步骤）
  ROBOT_SSH_PASSWORD    SSH 密码（配合 ssh_askpass 使用）
"""
import os, subprocess, base64

ROBOT_IP = os.environ.get("ROBOT_IP", "192.168.3.192")
SUDO_PW = os.environ.get("ROBOT_SUDO_PASSWORD", "")

env = {"SSH_ASKPASS": "/tmp/askpass-x86.sh", "SSH_ASKPASS_REQUIRE": "force", "DISPLAY": ":0"}
ssh = ["ssh", "-o", "StrictHostKeyChecking=no", "-o", "PreferredAuthentications=password", "-o", "PubkeyAuthentication=no", f"ubuntu@{ROBOT_IP}"]

# 部署 teleop_arm.py
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "teleop_arm.py")) as f:
    b64 = base64.b64encode(f.read().encode()).decode()
r = subprocess.run(ssh + [f"echo {b64} | base64 -d > /home/ubuntu/hand_pkgs/teleop_arm.py && echo teleop-ok"], capture_output=True, text=True, timeout=10, env=env)
print("teleop:", r.stdout.strip())

# 部署 grasp_eval.py
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "grasp_eval.py")) as f:
    b64 = base64.b64encode(f.read().encode()).decode()
r = subprocess.run(ssh + [f"echo {b64} | base64 -d > /tmp/grasp_eval.py && echo grasp-ok"], capture_output=True, text=True, timeout=10, env=env)
print("grasp:", r.stdout.strip())

# 停止旧 service + 启动新 teleop（前台，输出前几行）
stop_cmd = f"echo {SUDO_PW} | sudo -S systemctl stop arm-teleop 2>/dev/null; " if SUDO_PW else ""
r = subprocess.run(ssh + [
    stop_cmd +
    "source /home/ubuntu/data/param/ros2_setup.bash && "
    "source /home/ubuntu/ros2ws/install/setup.bash && "
    "export PYTHONPATH=/home/ubuntu/hand_pkgs:\\$PYTHONPATH && "
    "timeout 6 python3 /home/ubuntu/hand_pkgs/teleop_arm.py 2>&1"
], capture_output=True, text=True, timeout=15, env=env)
print("run:", r.stdout[-300:] if r.stdout else r.stderr[:200])
