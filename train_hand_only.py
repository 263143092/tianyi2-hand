#!/usr/bin/env python3
"""
因时 RH56 灵巧手 — 11cm 小勺子·勺柄自学习抓取训练
═══════════════════════════════════════════════════════
基于 robot-games/hand_control/ 实测代码的 spoon 手势
赛项：粉末称量D | 勺子：ABS/32g/11cm | 精度：0.2mm/100Hz

手势来源：gestures.py "spoon" — 5指全握扣住勺柄
  ROS2:   {LITTLE:0.3, RING:0.3, MIDDLE:0.35, FORE:0.4, THUMB_BEND:0.35, THUMB_ROTATION:0.5}
  Modbus: [500, 650, 600, 650, 700, 700]   (thumb_rot, thumb_bend, fore, middle, ring, little)

坐标约定：
  ROS2:  position 0~1, 0=握紧 1=张开
  Modbus: 0~1000, 0=张开 1000=握紧  （与 ROS2 反相）
  Modbus = (1.0 - ROS2_pos) * 1000
═══════════════════════════════════════════════════════
"""

import time
import struct
import serial
import numpy as np
from bayesian_optimization import BayesianOptimization

# ══════════════════ 灵巧手 Modbus 驱动 ══════════════════

class RH56Hand:
    """因时 RH56 灵巧手 — Modbus RTU 直连驱动

    寄存器地址（因时官方手册）：
      ANGLE_SET = 1486  # 目标角度 (0~1000, 0=张开 1000=握紧)
      FORCE_SET = 1498  # 力矩上限 (0~1000, 对应 0~1000g)
      ANGLE_ACT = 1546  # 实际角度
      FORCE_ACT = 1582  # 实际受力 (g)

    寄存器顺序（与 ROS2 手指 ID 不同）：
      [0]=拇指旋转 [1]=拇指弯曲 [2]=食指 [3]=中指 [4]=无名指 [5]=小指

    ROS2 手指 ID（对照 gestures.py）：
      1=小指 2=无名指 3=中指 4=食指 5=拇指弯曲 6=拇指旋转
    """

    def __init__(self, port='/dev/cu.usbserial-14140', baudrate=115200, slave_id=1):
        self.slave_id = slave_id
        self.REG_ANGLE_SET = 1486
        self.REG_FORCE_SET = 1498
        self.REG_ANGLE_ACT = 1546
        self.REG_FORCE_ACT = 1582

        self.ser = serial.Serial(port, baudrate, timeout=0.3)
        print(f"✅ 灵巧手已连接: {port}")

    def _crc16(self, data: bytes) -> bytes:
        crc = 0xFFFF
        for b in data:
            crc ^= b
            for _ in range(8):
                crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
        return struct.pack('<H', crc)

    def write_regs(self, start_reg, values):
        cnt = len(values)
        msg = struct.pack('>BBHHB', self.slave_id, 0x10, start_reg, cnt, cnt * 2)
        for v in values:
            msg += struct.pack('>H', int(v))
        msg += self._crc16(msg)
        self.ser.write(msg)
        time.sleep(0.02)

    def read_regs(self, start_reg, count):
        msg = struct.pack('>BBHH', self.slave_id, 0x03, start_reg, count)
        msg += self._crc16(msg)
        self.ser.write(msg)
        time.sleep(0.05)
        resp = self.ser.read(5 + count * 2)
        if len(resp) >= 5 + count * 2:
            return list(struct.unpack(f'>{count}H', resp[3:3 + count * 2]))
        return [0] * count

    def read_fingers(self):
        """读 6 个手指实际角度 + 受力
        返回顺序：[拇指旋转, 拇指弯曲, 食指, 中指, 无名指, 小指]
        """
        angles = self.read_regs(self.REG_ANGLE_ACT, 6)
        forces = self.read_regs(self.REG_FORCE_ACT, 6)
        return angles, forces

    def open_hand(self):
        """完全张开（对应 ROS2 gesture 'open'）"""
        self.write_regs(self.REG_FORCE_SET, [500] * 6)
        self.write_regs(self.REG_ANGLE_SET, [0] * 6)
        time.sleep(0.6)

    def spoon_grasp(self, tightness, force_limit):
        """
        执行 spoon 手势抓取（基于 gestures.py "spoon" 的实测值）。

        spoon 手势 Modbus 基准值（来自 gestures.py）：
          [拇指旋转=500, 拇指弯曲=650, 食指=600, 中指=650, 无名指=700, 小指=700]

        tightness: 松紧系数 (0.5~1.5)
          - 1.0 = 默认 spoon 手势
          - <1.0 = 更松（手指张得更开）
          - >1.0 = 更紧（手指握得更拢）
        force_limit: 握力上限 g (10~200, 针对 32g 勺子)

        所有 5 指参与抓握——这是 "全指半握扣住勺柄" 的标准动作。
        """
        # spoon 手势基准值 (Modbus)
        base = np.array([500, 650, 600, 650, 700, 700], dtype=float)

        # 按 tightness 缩放（钳制在 0~1000）
        targets = np.clip(base * tightness, 0, 1000).astype(int)

        self.write_regs(self.REG_FORCE_SET, [int(force_limit)] * 6)
        self.write_regs(self.REG_ANGLE_SET, targets.tolist())
        time.sleep(0.6)

        return targets

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()


# ══════════════════ 抓取判定 ══════════════════

def classify_spoon_grasp(angles, forces, target_angles):
    """
    基于手指传感器数据，自动判定抓到了勺柄 / 勺头 / 还是空了。

    判定原理（结合 gestures.py spoon 手势值分析）：

    spoon 手势期望手指角度（Modbus）≈ [500, 650, 600, 650, 700, 700]
    即手指约合拢 60~70%。

    ┌──────────┬───────────────────────┬─────────────────────┐
    │  结果    │  手指实际角度 vs 目标  │  受力特征           │
    ├──────────┼───────────────────────┼─────────────────────┤
    │ ✅ 勺柄  │ 接近目标 (差值<150)   │ 中等 (20~150g)      │
    │          │ 窄柄 → 手指深合到位   │                     │
    ├──────────┼───────────────────────┼─────────────────────┤
    │ ❌ 勺头  │ 远小于目标 (差值>200) │ 触限 (力≈force_Limit)│
    │          │ 宽头 → 手指被挡住     │                     │
    ├──────────┼───────────────────────┼─────────────────────┤
    │ 💨 空抓  │ 接近目标 (差值<100)   │ 极小 (<15g)         │
    │          │ 合到底无阻力          │                     │
    └──────────┴───────────────────────┴─────────────────────┘
    """
    # 取核心三指的数据（食指、中指、拇指弯曲）
    # Modbus 顺序: [thumb_rot, thumb_bend, fore, middle, ring, little]
    core_indices = [1, 2, 3]  # thumb_bend, fore, middle
    core_angles = [angles[i] for i in core_indices]
    core_targets = [target_angles[i] for i in core_indices]
    core_forces = [forces[i] for i in core_indices]

    avg_angle = np.mean(core_angles)
    avg_target = np.mean(core_targets)
    avg_force = np.mean(core_forces)
    angle_diff = avg_target - avg_angle  # 正值=没合到位，负值=合过头

    # 所有手指的平均力
    all_force = np.mean(forces)

    # ===== 判定 A：空抓 =====
    # 手指合到了目标角度附近但没有任何阻力
    if abs(angle_diff) < 120 and all_force < 15:
        return "miss", (f"空抓（角度={avg_angle:.0f}/目标≈{avg_target:.0f}, "
                        f"全指力={all_force:.0f}g）——无阻力")

    # ===== 判定 B：勺头 =====
    # 手指被宽大的勺头挡住，合不到位（实际角度显著小于目标），且力很大
    if angle_diff > 180 and all_force > 20:
        return "head", (f"勺头🥄（角度={avg_angle:.0f}/目标≈{avg_target:.0f}, "
                        f"差值={angle_diff:.0f}, 力={all_force:.0f}g）——宽头阻挡，合不到位")

    # ===== 判定 C：勺柄 =====
    # 手指接近目标角度，且有适量力反馈
    if abs(angle_diff) < 180 and all_force >= 18:
        return "handle", (f"勺柄✅（角度={avg_angle:.0f}/目标≈{avg_target:.0f}, "
                          f"差值={angle_diff:.0f}, 力={all_force:.0f}g）——窄柄，深合到位")

    # ===== 边界 =====
    if all_force < 10:
        return "miss", f"疑似空抓（力={all_force:.0f}g 太小）"

    return "uncertain", (f"不确定（角度={avg_angle:.0f}/目标≈{avg_target:.0f}, "
                         f"差={angle_diff:.0f}, 力={all_force:.0f}g）")


# ══════════════════ 训练主逻辑 ══════════════════

hand = None
trial = 0

def evaluate_policy(force_limit, tightness):
    """
    贝叶斯优化器评估函数。

    参数:
      force_limit: 握力上限 g (20 ~ 150)
      tightness:   松紧系数 (0.6 ~ 1.3)，1.0 = 默认 spoon 手势

    奖励设计（针对 32g ABS 勺子）：
      ✅ 勺柄 → 100 - 握力×0.3 - |tightness-1.0|×80  （力越轻、手势越接近基线越好）
      ❌ 勺头 → -40
      💨 空抓 → -20
      ❓ 不确定 → -5
    """
    global trial
    trial += 1
    f_val = int(force_limit)

    print(f"\n{'─'*50}")
    print(f"🔬 第 {trial} 轮: 握力上限={f_val}g, 松紧系数={tightness:.3f}")
    print(f"{'─'*50}")

    # 1. 张开等待
    hand.open_hand()
    time.sleep(0.2)

    # 2. 执行 spoon 手势抓取
    targets = hand.spoon_grasp(tightness, f_val)
    print(f"  🎯 目标角度: [拇转={targets[0]} 拇弯={targets[1]} 食={targets[2]} "
          f"中={targets[3]} 无={targets[4]} 小={targets[5]}]")

    # 3. 读取传感器反馈
    angles, forces = hand.read_fingers()

    print(f"  📐 实际角度: [拇转={angles[0]} 拇弯={angles[1]} 食={angles[2]} "
          f"中={angles[3]} 无={angles[4]} 小={angles[5]}]")
    print(f"  ⚡ 实际受力: [拇转={forces[0]} 拇弯={forces[1]} 食={forces[2]} "
          f"中={forces[3]} 无={forces[4]} 小={forces[5]}]g")

    # 4. 分类
    result, detail = classify_spoon_grasp(angles, forces, targets)
    print(f"  🏷️  {detail}")

    # 5. 打分
    if result == "handle":
        # 抓到勺柄！握力轻 + 手势偏离少 = 高分
        gesture_penalty = abs(tightness - 1.0) * 80
        force_penalty = f_val * 0.25
        reward = 100.0 - force_penalty - gesture_penalty
        print(f"  🎉 奖励 = {reward:.1f} (力罚={force_penalty:.1f} 姿态罚={gesture_penalty:.1f})")
    elif result == "head":
        reward = -40.0
        print(f"  ❌ 奖励 = {reward:.1f}")
    elif result == "miss":
        reward = -20.0
        print(f"  💨 奖励 = {reward:.1f}")
    else:
        reward = -5.0
        print(f"  ❓ 奖励 = {reward:.1f}")

    # 6. 复原
    hand.open_hand()
    time.sleep(0.2)

    return reward


# ══════════════════ 主入口 ══════════════════

if __name__ == '__main__':
    print("""
╔══════════════════════════════════════════════════════════╗
║     🤖 RH56 灵巧手 · 11cm小勺子勺柄自学习训练          ║
║     ════════════════════════════════════════════════     ║
║     基于 robot-games/hand_control/ 实测 spoon 手势      ║
║     赛项: 粉末称量D | 勺子: ABS/32g/11cm               ║
║     精度: 0.2mm | 频率: 100Hz | 负载: 3kg              ║
╚══════════════════════════════════════════════════════════╝

🖐️  spoon 手势（来自 gestures.py 实测值）：
    "全指半握扣住勺柄" — 五指同时包裹勺柄

    ROS2 position (0=紧 1=开):
      小指:0.30  无名指:0.30  中指:0.35  食指:0.40
      拇指弯曲:0.35  拇指旋转:0.50

    换算 Modbus (0=开 1000=紧):
      拇转:500  拇弯:650  食指:600  中指:650  无名指:700  小指:700

┌────────────────────────────────────────────────┐
│                                                │
│   ① 手背平贴桌面（掌心朝上，像托盘）           │
│   ② 五指微曲，形成包裹姿态                     │
│   ③ 勺子水平放在掌心，穿过五指之间             │
│   ④ 闭合时五指同时包裹勺柄                     │
│                                                │
│        ╭── 拇指 ──╮                           │
│        │           │                           │
│     ╭── 食指 ──────┤  ← 11cm 勺子             │
│     ├── 中指 ──────┤     横穿掌心              │
│     ├── 无名指 ────┤                           │
│     ╰── 小指 ──────╯                           │
│                                                │
│   这是"5指全握"，不是"3指对捏"！               │
│                                                │
└────────────────────────────────────────────────┘

📋 每轮训练操作：
   随机放置勺子（有时勺柄在掌心，有时勺头在掌心）
   手掌闭合 → 读传感器 → 自动判定柄/头/空 → 学习最优参数

⚠️  15 轮（3 随机探索 + 12 定向优化），约 5 分钟
""")

    input("👉 准备好后按 Enter 开始...")

    hand = RH56Hand('/dev/cu.usbserial-14140')

    # 搜索空间（基于 spoon 手势实测值）
    pbounds = {
        'force_limit': (20, 150),     # 握力 20~150g（32g 勺子轻握即可）
        'tightness':   (0.6, 1.3),    # 松紧系数（1.0=默认spoon手势）
    }

    optimizer = BayesianOptimization(
        f=evaluate_policy,
        pbounds=pbounds,
        random_state=42,
    )

    print("\n🔍 开始探索...\n")
    optimizer.maximize(init_points=3, n_iter=12)

    best = optimizer.max
    best_force = int(best['params']['force_limit'])
    best_tightness = best['params']['tightness']

    # 计算最优 Modbus 角度
    base = np.array([500, 650, 600, 650, 700, 700])
    best_angles = np.clip(base * best_tightness, 0, 1000).astype(int)

    print("\n" + "=" * 55)
    print("🏆 训练完成！最优勺柄抓取参数：")
    print(f"   force_limit  = {best_force} g")
    print(f"   tightness    = {best_tightness:.3f}")
    print(f"   max_reward   = {best['target']:.1f}")
    print()
    print("📌 竞赛固件参数（直接写入 Modbus）：")
    print(f"   hand.write_regs(1486, {best_angles.tolist()})")
    print(f"   hand.write_regs(1498, [{best_force}] * 6)")
    print()
    print("   对应 ROS2 position（在机器人上使用时）：")
    ros2_pos = [f"{(1 - a/1000):.2f}" for a in best_angles]
    print(f"   [小指={ros2_pos[5]} 无名指={ros2_pos[4]} 中指={ros2_pos[3]} "
          f"食指={ros2_pos[2]} 拇弯={ros2_pos[1]} 拇转={ros2_pos[0]}]")
    print("=" * 55)

    hand.close()
