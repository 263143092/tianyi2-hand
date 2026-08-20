"""预设手势库。值 = 张开度 0~1(0=握紧,1=张开)。

⚠ 初值为经验估计,首次实机联调后把实测好使的数值回填到这里并更新 CLAUDE.md 工作日志。
按 8 个赛项的动作需求设计。
"""
from .hand_controller import Finger as F

GESTURES = {
    # ---- 基础 ----
    "open": {  # 全张开(待命/放手位)
        F.LITTLE: 1.0, F.RING: 1.0, F.MIDDLE: 1.0,
        F.FORE: 1.0, F.THUMB_BEND: 1.0, F.THUMB_ROTATION: 0.5,
    },
    "fist": {  # 全握
        F.LITTLE: 0.0, F.RING: 0.0, F.MIDDLE: 0.0,
        F.FORE: 0.0, F.THUMB_BEND: 0.05, F.THUMB_ROTATION: 0.2,
    },

    # ---- 赛项 7:镊子夹豆(指尖对捏) ----
    "pinch": {  # 捏合(夹住)
        F.LITTLE: 0.9, F.RING: 0.9, F.MIDDLE: 0.85,
        F.FORE: 0.1, F.THUMB_BEND: 0.1, F.THUMB_ROTATION: 0.55,
    },
    "pinch_open": {  # 捏持预备(指尖留出进出工件的缝)
        F.LITTLE: 0.9, F.RING: 0.9, F.MIDDLE: 0.85,
        F.FORE: 0.5, F.THUMB_BEND: 0.5, F.THUMB_ROTATION: 0.55,
    },

    # ---- 赛项 2:粉末称量(持勺) ----
    "spoon": {  # 全指半握扣住勺柄
        F.LITTLE: 0.3, F.RING: 0.3, F.MIDDLE: 0.35,
        F.FORE: 0.4, F.THUMB_BEND: 0.35, F.THUMB_ROTATION: 0.5,
    },

    # ---- 赛项 1/4/5/6:持工具(电批/锤/开瓶器/美工刀,大力全握) ----
    "hammer": {  # 全握+拇指扣压,抓圆柱柄
        F.LITTLE: 0.05, F.RING: 0.05, F.MIDDLE: 0.05,
        F.FORE: 0.1, F.THUMB_BEND: 0.2, F.THUMB_ROTATION: 0.3,
    },

    # ---- 赛项 8:线缆插头(精密对捏,介于 pinch 与 pinch_open 之间) ----
    "plug": {
        F.LITTLE: 0.85, F.RING: 0.85, F.MIDDLE: 0.8,
        F.FORE: 0.25, F.THUMB_BEND: 0.25, F.THUMB_ROTATION: 0.5,
    },

    # ---- 测试/表演 ----
    "point": {  # 食指指(食指张,其余握)
        F.LITTLE: 0.0, F.RING: 0.0, F.MIDDLE: 0.0,
        F.FORE: 1.0, F.THUMB_BEND: 0.3, F.THUMB_ROTATION: 0.3,
    },
    "ok": {  # OK 圈
        F.LITTLE: 0.9, F.RING: 0.9, F.MIDDLE: 0.9,
        F.FORE: 0.05, F.THUMB_BEND: 0.05, F.THUMB_ROTATION: 0.5,
    },
    "scissor": {  # 剪刀(食中指张)
        F.LITTLE: 0.0, F.RING: 0.0, F.MIDDLE: 1.0,
        F.FORE: 1.0, F.THUMB_BEND: 0.0, F.THUMB_ROTATION: 0.3,
    },
}
