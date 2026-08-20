#!/usr/bin/env python3
"""
天轶双臂 IK求解器 (基于URDF Pinocchio 4.0) | by hppy
=========================================
URDF: 15 joints (universe[0]+左臂[1-7]+右臂[8-14]), nq=14
  q[0-6]  → URDF[1-7]  → motor[11-17]  (左臂)
  q[7-13] → URDF[8-14] → motor[21-27]  (右臂)
TCP: left_tcp[40] / right_tcp[72]
=========================================
"""
import numpy as np

URDF_PATH = "/home/ubuntu/XARM/install/tiangong2_description/share/tiangong2_description/urdf/tianyi2_description_dual.urdf"

# q-index → motor ID mapping (nq=14, universe is index 0 with nq=0)
LEFT_Q_IDX  = [0,1,2,3,4,5,6]      # q indices for left arm
LEFT_MOTOR  = [11,12,13,14,15,16,17]
RIGHT_Q_IDX = [7,8,9,10,11,12,13]   # q indices for right arm
RIGHT_MOTOR = [21,22,23,24,25,26,27]

# 关节限位 (物理安全范围) — 对应于 q 索引
LEFT_LIMITS = {
    0: (-0.70, -0.40),   # 11 shoulder_pitch
    1: (-0.45, 0.25),    # 12 shoulder_roll
    2: (-0.30, 0.30),    # 13 shoulder_yaw
    3: (-1.10, -0.55),   # 14 elbow_pitch
    4: (-0.30, 0.30),    # 15 elbow_yaw
    5: (-0.30, -0.10),   # 16 wrist_pitch
    6: (-0.30, 0.30),    # 17 wrist_roll
}

RIGHT_LIMITS = {
    7:  (-0.70, -0.40),  # 21 shoulder_pitch
    8:  (-0.25, 0.45),   # 22 shoulder_roll
    9:  (-0.30, 0.30),   # 23 shoulder_yaw
    10: (-1.10, -0.55),  # 24 elbow_pitch
    11: (-0.30, 0.30),   # 25 elbow_yaw
    12: (-0.30, -0.10),  # 26 wrist_pitch
    13: (-0.30, 0.30),   # 27 wrist_roll
}

# 初始猜测 (接近抓取姿态，加速收敛)
LEFT_Q0  = [-0.55, -0.10, 0.0, -0.75, 0.0, -0.15, 0.0]
RIGHT_Q0 = [-0.55, 0.10,  0.0, -0.75, 0.0, -0.15, 0.0]


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class ArmIK:
    def __init__(self, side="left"):
        self.side = side
        self.model = None
        self.data = None
        if side == "left":
            self.q_idx = LEFT_Q_IDX
            self.motor_ids = LEFT_MOTOR
            self.limits = LEFT_LIMITS
            self.q0_arm = LEFT_Q0
            self.tcp_name = "left_tcp"
        else:
            self.q_idx = RIGHT_Q_IDX
            self.motor_ids = RIGHT_MOTOR
            self.limits = RIGHT_LIMITS
            self.q0_arm = RIGHT_Q0
            self.tcp_name = "right_tcp"
        self.frame_id = None
        self._load_model()

    def _load_model(self):
        try:
            import pinocchio as pin
            self.model = pin.buildModelFromUrdf(URDF_PATH)
            self.data = self.model.createData()
            self.frame_id = self.model.getFrameId(self.tcp_name)
            print(f"✅ IK: {self.side}臂 nq={self.model.nq} TCP={self.tcp_name}[{self.frame_id}]")
        except Exception as e:
            print(f"⚠️ Pinocchio 不可用({e})")

    def solve(self, target_xyz, target_rpy=None):
        if self.model is None:
            return None
        return self._solve_pinocchio(target_xyz, target_rpy)

    def _solve_pinocchio(self, xyz, rpy):
        import pinocchio as pin

        if rpy is not None:
            R = pin.rpy.rpyToMatrix(rpy[0], rpy[1], rpy[2])
        else:
            R = pin.rpy.rpyToMatrix(0, 0, 0)
        target = pin.SE3(R, np.array(xyz))

        # Start from grasp-like initial guess (way better than neutral zeros)
        q = pin.neutral(self.model)
        active = np.array(self.q_idx, dtype=int)
        for i, qi in enumerate(active):
            q[qi] = self.q0_arm[i]

        EPS = 1e-4
        IT_MAX = 1000
        DT = 0.2

        for it in range(IT_MAX):
            pin.forwardKinematics(self.model, self.data, q)
            pin.updateFramePlacements(self.model, self.data)

            cur = self.data.oMf[self.frame_id]
            delta = target.actInv(cur)
            err = pin.log(delta).vector

            if np.linalg.norm(err[:3]) < EPS:
                break

            J_full = pin.computeFrameJacobian(self.model, self.data, q,
                                              self.frame_id,
                                              pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
            J = J_full[:, active]

            JTJ = J.T @ J
            v_active = np.linalg.solve(JTJ + DT * np.eye(len(active)), J.T @ err)

            # Apply with joint limit clamping
            nq = self.model.nq
            dq = np.zeros(nq)
            for i, qi in enumerate(active):
                dq[qi] = -v_active[i]
            q_new = pin.integrate(self.model, q, dq)

            # Clamp active joints to limits
            for i, qi in enumerate(active):
                lo, hi = self.limits.get(qi, (-3.14, 3.14))
                q_new[qi] = clamp(q_new[qi], lo, hi)

            q = q_new

        # Map to motor IDs
        result = {}
        for i, mid in enumerate(self.motor_ids):
            result[mid] = float(q[active[i]])
        return result

    def graspnet_to_joints(self, grasp_pose):
        xyz = grasp_pose[:3]
        rpy = grasp_pose[3:6] if len(grasp_pose) >= 6 else None
        return self.solve(xyz, rpy)


class DualArmIK:
    def __init__(self):
        self.left_ik = ArmIK("left")
        self.right_ik = ArmIK("right")

    def solve_grasp(self, side, xyz, rpy=None):
        ik = self.left_ik if side == "L" else self.right_ik
        return ik.solve(xyz, rpy)


def test():
    print("=== 左臂 IK ===")
    ik_l = ArmIK("left")
    r = ik_l.solve([0.35, -0.15, 0.25])
    print(f"左臂: {r}")

    print("\n=== 右臂 IK ===")
    ik_r = ArmIK("right")
    r2 = ik_r.solve([0.35, 0.15, 0.25])
    print(f"右臂: {r2}")


if __name__ == "__main__":
    test()
