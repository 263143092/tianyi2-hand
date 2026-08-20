#!/usr/bin/env python3
"""
因时 RH56 实时传感器查看器 — 验证通信 + 观察 spoon 手势抓取数据

基于 robot-games/hand_control/gestures.py 实测值：
  spoon 手势 Modbus: [拇转500, 拇弯650, 食600, 中650, 无700, 小700]
  (对应 ROS2 position: 小指0.30 无名指0.30 中指0.35 食指0.40 拇弯0.35 拇转0.50)

按键:
  o     → 张开手掌
  s     → spoon 手势抓取（默认松紧1.0 + 力80g）
  s 力  → 自定义力，如 s 50
  s 力 松紧 → 自定义力+松紧，如 s 60 1.2
  r     → 实时读取传感器 + 自动判定
  q     → 退出

Ctrl+C 退出
"""

import time
import struct
import serial
import numpy as np

REG_ANGLE_SET = 1486
REG_FORCE_SET = 1498
REG_ANGLE_ACT = 1546
REG_FORCE_ACT = 1582

# spoon 手势基准 (Modbus, 来自 gestures.py)
SPOON_BASE = np.array([500, 650, 600, 650, 700, 700])
FINGER_NAMES = ["拇转", "拇弯", "食指", "中指", "无名指", "小指"]


class RH56:
    def __init__(self, port='/dev/cu.usbserial-14140', baudrate=115200, slave_id=1):
        self.slave_id = slave_id
        self.ser = serial.Serial(port, baudrate, timeout=0.3)
        print(f"✅ 连接: {port}")

    def _crc16(self, data):
        crc = 0xFFFF
        for pos in data:
            crc ^= pos
            for _ in range(8):
                crc >>= 1
                if crc & 1:
                    crc ^= 0xA001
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
        response = self.ser.read(5 + count * 2)
        if len(response) >= 5 + count * 2:
            return list(struct.unpack(f'>{count}H', response[3:3 + count * 2]))
        return [0] * count

    def read_fingers(self):
        a = self.read_regs(REG_ANGLE_ACT, 6)
        f = self.read_regs(REG_FORCE_ACT, 6)
        return a, f

    def open_hand(self):
        self.write_regs(REG_FORCE_SET, [500] * 6)
        self.write_regs(REG_ANGLE_SET, [0] * 6)
        time.sleep(0.5)

    def spoon_grasp(self, force=80, tightness=1.0):
        targets = np.clip(SPOON_BASE * tightness, 0, 1000).astype(int)
        self.write_regs(REG_FORCE_SET, [int(force)] * 6)
        self.write_regs(REG_ANGLE_SET, targets.tolist())
        time.sleep(0.5)
        return targets


def classify(angles, forces, targets):
    """自动判定抓取结果"""
    core_idx = [1, 2, 3]  # 拇弯, 食, 中
    avg_angle = np.mean([angles[i] for i in core_idx])
    avg_target = np.mean([targets[i] for i in core_idx])
    avg_force = np.mean([forces[i] for i in core_idx])
    all_force = np.mean(forces)
    diff = avg_target - avg_angle

    if abs(diff) < 120 and all_force < 15:
        return "💨 空抓"
    elif diff > 180 and all_force > 20:
        return "🥄 勺头！（宽头阻挡）"
    elif abs(diff) < 180 and all_force >= 18:
        return "✅ 勺柄！（窄柄深合）"
    else:
        return "❓ 不确定"


def main():
    hand = RH56('/dev/cu.usbserial-14140')

    print("""
╔══════════════════════════════════════════════════╗
║   RH56 传感器查看器 · spoon 手势验证            ║
║                                                  ║
║  spoon 手势 (来自 gestures.py 实测):             ║
║    Modbus: 拇转500 拇弯650 食600 中650 无700 小700║
║    ROS2:   小指0.30 无名0.30 中0.35 食0.40       ║
║            拇弯0.35 拇转0.50                     ║
║                                                  ║
║  参考判定阈值:                                   ║
║    勺柄 ✅: 角度接近目标, 力 20~150g             ║
║    勺头 ❌: 角度远小于目标, 力大 (被宽头挡住)    ║
║    空抓 💨: 角度接近目标, 力 <15g               ║
║                                                  ║
║  按键: o=张开 s=抓取 r=读数 q=退出               ║
╚══════════════════════════════════════════════════╝
""")

    while True:
        try:
            cmd = input("\n👉 命令> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if cmd == 'q':
            break
        elif cmd == 'o':
            hand.open_hand()
            print("  ✋ 已张开")
        elif cmd == 'r':
            a, f = hand.read_fingers()
            # 打印
            print(f"  📐 角度: " + " ".join(f"{n}={a[i]}" for i, n in enumerate(FINGER_NAMES)))
            print(f"  ⚡ 受力: " + " ".join(f"{n}={f[i]}g" for i, n in enumerate(FINGER_NAMES)))
            # 自动判定
            tag = classify(a, f, SPOON_BASE)
            core = [1, 2, 3]
            print(f"  🏷️  判定: {tag}")
            print(f"      (核心三指平均角度={np.mean([a[i] for i in core]):.0f}, "
                  f"平均力={np.mean([f[i] for i in core]):.0f}g)")
        elif cmd.startswith('s'):
            parts = cmd.split()
            force = float(parts[1]) if len(parts) > 1 else 80
            tightness = float(parts[2]) if len(parts) > 2 else 1.0
            targets = hand.spoon_grasp(force, tightness)
            print(f"  🤏 spoon 抓取: 力={force}g, 松紧={tightness}")
            print(f"  🎯 目标: " + " ".join(f"{n}={targets[i]}" for i, n in enumerate(FINGER_NAMES)))
        else:
            print("  ⚠️ 未知命令。o=张开 s=抓取 r=读数 q=退出")

    hand.ser.close()
    print("👋 已退出")


if __name__ == '__main__':
    main()
