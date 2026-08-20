#!/usr/bin/env python3
"""
因时 RH56 灵巧手 — 贝叶斯优化自学习抓勺子训练脚本
端口：/dev/cu.usbserial-14140（自动检测 CH340 USB 串口芯片）
"""

import time
import struct
import serial
from bayesian_optimization import BayesianOptimization

# ==================== 灵巧手 Modbus 驱动 ====================

class InspireHandRL:
    def __init__(self, port='/dev/cu.usbserial-14140', baudrate=115200, slave_id=1):
        self.slave_id = slave_id
        # 因时 RH56 系列官方 Modbus 寄存器地址
        self.REG_ANGLE_SET = 1486  # 写：目标角度 (0~1000)
        self.REG_FORCE_SET = 1498  # 写：力矩上限 (0~1000)
        self.REG_ANGLE_ACT = 1546  # 读：实际角度 (0~1000)
        self.REG_FORCE_ACT = 1582  # 读：实际受力克数 (g)

        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.3)
            print(f"✅ 成功连接灵巧手串口: {port}")
        except Exception as e:
            print(f"❌ 串口连接失败: {e}")
            print(f"   可用端口: {[p for p in ['/dev/cu.usbserial-14140']]}")
            raise

    def _crc16(self, data: bytes) -> bytes:
        crc = 0xFFFF
        for pos in data:
            crc ^= pos
            for _ in range(8):
                if (crc & 0x0001) != 0:
                    crc >>= 1
                    crc ^= 0xA001
                else:
                    crc >>= 1
        return struct.pack('<H', crc)

    def write_registers(self, start_reg, values):
        count = len(values)
        data = struct.pack('>BBHHB', self.slave_id, 0x10, start_reg, count, count * 2)
        for v in values:
            data += struct.pack('>H', int(v))
        data += self._crc16(data)
        self.ser.write(data)
        time.sleep(0.02)

    def read_registers(self, start_reg, count):
        data = struct.pack('>BBHH', self.slave_id, 0x03, start_reg, count)
        data += self._crc16(data)
        self.ser.write(data)
        time.sleep(0.05)
        response = self.ser.read(5 + count * 2)
        if len(response) >= 5 + count * 2:
            return list(struct.unpack(f'>{count}H', response[3:3 + count * 2]))
        print(f"  ⚠️  读取寄存器超短响应: {len(response)} 字节（期望 {5 + count * 2}）")
        return [0] * count

    def get_realtime_status(self):
        """读取手指实际角度和实际受力"""
        angles = self.read_registers(self.REG_ANGLE_ACT, 6)
        forces = self.read_registers(self.REG_FORCE_ACT, 6)
        return angles, forces

    def open_hand(self):
        """完全张开手掌"""
        self.write_registers(self.REG_FORCE_SET, [500] * 6)
        self.write_registers(self.REG_ANGLE_SET, [0] * 6)
        time.sleep(0.8)

    def close(self):
        """关闭串口"""
        if self.ser and self.ser.is_open:
            self.ser.close()


# ==================== 机械臂模拟接口 ====================

class DummyArm:
    """机械臂模拟 — 请替换为你的真实机械臂控制代码"""

    def lift_and_shake(self):
        """微抬 5 厘米并轻微晃动，测试勺子是否会滑落"""
        print("  [机械臂动作] 抬升 5cm 并轻微晃动...")
        time.sleep(1.0)

    def reset_position(self):
        """复位放回桌面"""
        print("  [机械臂动作] 复位回到起始位置...")
        time.sleep(0.5)


# ==================== 训练环境 ====================

hand = None  # 全局，main 中初始化
arm = DummyArm()


def evaluate_policy(force_limit, pinch_angle):
    """
    环境评估函数 — 贝叶斯优化器每次迭代调用一次
    force_limit:  握力上限 (50 ~ 400)
    pinch_angle:  合拢目标角度 (400 ~ 800)

    返回值：奖励分数（越高越好）
    """
    f_val = int(force_limit)
    p_val = int(pinch_angle)

    print(f"\n--- 🤖 尝试参数: 握力Limit={f_val}, 合拢角度={p_val} ---")

    # 1. 张开手掌准备抓取
    hand.open_hand()

    # 2. 设定握力上限和目标姿态（三指捏：拇指+食指+中指）
    hand.write_registers(hand.REG_FORCE_SET, [f_val] * 6)
    # [拇指旋转, 拇指闭合, 食指, 中指, 无名指, 小指]
    hand.write_registers(hand.REG_ANGLE_SET, [700, p_val, p_val, p_val, 1000, 1000])
    time.sleep(1.0)

    # 3. 读取传感器反馈
    act_angles, act_forces = hand.get_realtime_status()
    index_angle, index_force = act_angles[2], act_forces[2]

    print(f"  [反馈] 食指角度={index_angle}, 食指受力={index_force}g")

    # 判定 A：手指闭合到极限 → 捏空了
    if index_angle > 950 or index_force < 15:
        print("  ❌ 未接触勺子（捏空）→ 奖励 0")
        arm.reset_position()
        return 0.0

    # 4. 抬起测试
    arm.lift_and_shake()

    # 5. 晃动后再次检测
    _, act_forces_after = hand.get_realtime_status()
    if act_forces_after[2] < 15:
        print("  ❌ 抬起时滑落 → 奖励 0")
        arm.reset_position()
        return 0.0

    # 6. 成功！握力越轻得分越高
    reward = 100.0 - (f_val * 0.15)
    print(f"  🎉 抓稳！奖励={reward:.2f}")

    arm.reset_position()
    hand.open_hand()
    return reward


# ==================== 主程序 ====================

if __name__ == '__main__':
    print("=" * 55)
    print("  🤖 因时 RH56 灵巧手 · 贝叶斯自学习抓勺子训练")
    print("  端口: /dev/cu.usbserial-14140")
    print("=" * 55)

    # 初始化灵巧手
    hand = InspireHandRL(port='/dev/cu.usbserial-14140')

    # 搜索空间
    pbounds = {
        'force_limit': (50, 400),   # 握力上限
        'pinch_angle': (400, 850),  # 闭合目标角度
    }

    optimizer = BayesianOptimization(
        f=evaluate_policy,
        pbounds=pbounds,
        random_state=42,
    )

    print("\n🔍 开始自学习探索：3 次随机试探 + 12 次定向优化")
    print("   请在桌面上固定好勺子的位置\n")

    optimizer.maximize(init_points=3, n_iter=12)

    # 输出最优结果
    best = optimizer.max
    print("\n" + "=" * 55)
    print("🏆 训练完成！最优参数：")
    print(f"👉 最佳握力Limit (force_limit) : {int(best['params']['force_limit'])}")
    print(f"👉 最佳目标角度 (pinch_angle) : {int(best['params']['pinch_angle'])}")
    print(f"👉 最高得分 (Max Reward)       : {best['target']:.2f}")
    print("=" * 55)

    hand.close()
