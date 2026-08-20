"""单次 spoon 抓取评估 - 用 CLI 可靠方式控制手"""
import sys, json, time, subprocess

if len(sys.argv) < 3:
    print(json.dumps({"error": "usage: grasp_eval.py <force_limit> <tightness>"}))
    sys.exit(1)

force_limit = float(sys.argv[1])
tightness = float(sys.argv[2])

CLI = "python3 -m hand_control.hand_cli --side right"

def cli(cmd: str):
    full = f"source /home/ubuntu/data/param/ros2_setup.bash && source /home/ubuntu/ros2ws/install/setup.bash && export PYTHONPATH=/home/ubuntu/hand_pkgs:$PYTHONPATH && {cmd}"
    r = subprocess.run(["bash", "-c", full], capture_output=True, text=True, timeout=10)
    return r.stdout, r.stderr

# 设速度
cli(f"{CLI} speed 0.5")
time.sleep(0.2)

# 设力
cli(f"{CLI} force {force_limit:.3f}")
time.sleep(0.2)

# spoon 手势基准
base = {"1": 0.30, "2": 0.30, "3": 0.35, "4": 0.40, "5": 0.35, "6": 0.50}

# 计算目标位置
targets = {}
set_args = []
for k in sorted(base, key=int):
    v = base[k] * tightness
    v = max(0.0, min(1.0, v))
    targets[k] = round(v, 3)
    set_args.append(k)
    set_args.append(f"{v:.3f}")

# 用 set 命令设位置
cli(f"{CLI} set " + " ".join(set_args))
time.sleep(0.8)

# 用 probe 读状态
out, err = cli(f"{CLI} probe")
time.sleep(0.2)

# 解析 probe 输出
angles = {}
forces = {}
for line in out.split("\n"):
    parts = line.strip().split()
    if len(parts) >= 4:
        name_map = {"小指": "1", "无名指": "2", "中指": "3", "食指": "4", "拇指弯曲": "5", "拇指旋转": "6"}
        if parts[0] in name_map:
            fid = name_map[parts[0]]
            try:
                angles[fid] = float(parts[1])
                forces[fid] = float(parts[3])
            except ValueError:
                pass

result = {"targets": targets, "angles": angles, "forces": forces}
print(json.dumps(result))

# 复原
cli(f"{CLI} open")
