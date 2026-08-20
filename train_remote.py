#!/usr/bin/env python3
"""
RH56 灵巧手 · 远程自学习勺柄抓取训练
═══════════════════════════════════════════════════════
Mac：贝叶斯优化引擎
X86：ROS2 CLI 执行 spoon 手势 + 传感器回传
通过 SSH 通信
═══════════════════════════════════════════════════════
"""

import subprocess, json, time, sys
import numpy as np
from bayesian_optimization import BayesianOptimization

SSH_CMD = [
    "ssh", "-o", "StrictHostKeyChecking=no",
    "-o", "PreferredAuthentications=password",
    "-o", "PubkeyAuthentication=no",
    "ubuntu@192.168.3.192",
]

SSH_ENV = {
    "SSH_ASKPASS": "/tmp/askpass-x86.sh",
    "SSH_ASKPASS_REQUIRE": "force",
    "DISPLAY": ":0",
}

trial = 0


def robot_grasp(force_limit: float, tightness: float) -> dict | None:
    """遥控机器人执行 spoon 手势并回传传感器数据"""
    cmd = (
        "source /home/ubuntu/data/param/ros2_setup.bash && "
        "source /home/ubuntu/ros2ws/install/setup.bash && "
        "export PYTHONPATH=/home/ubuntu/hand_pkgs:\\$PYTHONPATH && "
        f"python3 /tmp/grasp_eval.py {force_limit:.3f} {tightness:.3f}"
    )
    full = SSH_CMD + [cmd]
    r = subprocess.run(full, capture_output=True, text=True, timeout=20, env=SSH_ENV)

    # 从 stdout 找 JSON
    for line in r.stdout.strip().split("\n"):
        line = line.strip()
        if line.startswith("{"):
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                continue
    return None


def classify(angles: dict, forces: dict) -> tuple:
    """
    基于 spoon 手势传感器判定抓取结果。
    ROS2 position: 0=紧 1=开

    针对 11cm/32g 勺子:
      ✅ 勺柄: 核心三指 pos 0.25~0.55 (合拢60~75%), force >0.02
      ❌ 勺头: 核心三指 pos 0.50~0.85 (只合30~50%, 宽头挡住), force >0.02
      💨 空抓: 核心三指 pos 接近目标, force <0.015
    """
    core = ["3", "4", "5"]
    pos = np.mean([angles.get(k, 0) for k in core])
    force = np.mean([forces.get(k, 0) for k in core])
    all_f = np.mean([forces.get(str(i), 0) for i in range(1, 7)])

    if pos < 0.55 and all_f < 0.015:
        return "miss", f"空抓 (pos={pos:.3f} force={all_f:.4f})"
    if pos > 0.55 and all_f > 0.02:
        return "head", f"勺头 (pos={pos:.3f} force={all_f:.4f})"
    if 0.20 <= pos <= 0.55 and all_f >= 0.018:
        return "handle", f"勺柄 (pos={pos:.3f} force={all_f:.4f})"
    if all_f < 0.01:
        return "miss", f"疑似空抓 (force={all_f:.4f})"
    return "uncertain", f"不确定 (pos={pos:.3f} force={all_f:.4f})"


def evaluate_policy(force_limit, tightness):
    global trial
    trial += 1

    print(f"\n{'─'*50}")
    print(f"🔬 第 {trial} 轮: force={force_limit:.3f}, tightness={tightness:.3f}")
    print(f"{'─'*50}")

    result = robot_grasp(force_limit, tightness)
    if result is None:
        print("  ❌ 通信失败")
        return 0.0

    angles = result.get("angles", {})
    forces = result.get("forces", {})
    targets = result.get("targets", {})

    print(f"  🎯 目标: {targets}")
    print(f"  📐 实际: {angles}")
    print(f"  ⚡ 受力: {forces}")

    label, detail = classify(angles, forces)
    print(f"  🏷️  {detail}")

    if label == "handle":
        reward = 100.0 - force_limit * 200 - abs(tightness - 1.0) * 80
    elif label == "head":
        reward = -40.0
    elif label == "miss":
        reward = -20.0
    else:
        reward = -5.0
    print(f"  ⭐ 奖励 = {reward:.1f}")
    return reward


if __name__ == "__main__":
    print("""
╔══════════════════════════════════════════════════════════╗
║     🤖 RH56 灵巧手 · 远程自学习勺柄抓取训练            ║
║     Mac ←WiFi→ X86 ←RS485→ RH56                        ║
║     基于 robot-games hand_control spoon 手势            ║
║     赛项: 粉末称量D | 勺子: ABS/32g/11cm               ║
╚══════════════════════════════════════════════════════════╝

📋 每轮操作：
   ① 把勺子放入手爪（有时放勺柄，有时放勺头）
   ② 脚本自动抓取 → 判定 → 学习
""")

    input("👉 准备好后按 Enter 开始训练...")

    pbounds = {
        "force_limit": (0.03, 0.25),
        "tightness": (0.6, 1.2),
    }

    optimizer = BayesianOptimization(f=evaluate_policy, pbounds=pbounds, random_state=42)

    print("\n🔍 共 15 轮 (3 随机 + 12 定向)...\n")
    optimizer.maximize(init_points=3, n_iter=12)

    best = optimizer.max
    bf = best["params"]["force_limit"]
    bt = best["params"]["tightness"]

    base = {"1": 0.30, "2": 0.30, "3": 0.35, "4": 0.40, "5": 0.35, "6": 0.50}
    best_pos = {k: round(v * bt, 3) for k, v in base.items()}

    print("\n" + "=" * 55)
    print("🏆 训练完成！")
    print(f"   force_limit    = {bf:.3f} (~{int(bf*1000)}g)")
    print(f"   tightness      = {bt:.3f}")
    print(f"   最优 ROS2 pos  = {best_pos}")
    print(f"   寄存器 1486     = { {k: int((1-v)*1000) for k,v in best_pos.items()} }")
    print(f"   寄存器 1498     = [{int(bf*1000)}] × 6")
    print("=" * 55)
