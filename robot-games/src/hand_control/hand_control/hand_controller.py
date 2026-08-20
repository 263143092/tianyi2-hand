"""因时灵巧手 ROS 2 控制封装(天轶2 / bodyctrl 接口)。

接口依据《Pro版天轶2.0 ROS2 SDK二次开发文档》§5.7:
- 状态 topic: /inspire_hand/state/{left,right}_hand  (sensor_msgs/JointState)
- 控制 topic: /inspire_hand/ctrl/{left,right}_hand   (sensor_msgs/JointState)
- 服务:      /inspire_hand/set_angle_flexible|set_force|set_speed|set_clear_error/{side}_hand
            (bodyctrl_msgs::srv::*,仅机器人本体可用)

关键约定(文档原文):
- position = "手指张开的百分比":0 = 完全握紧,1 = 完全张开
- force ratio: 0=0g, 1=1000g;  speed ratio: 1=全行程800ms, 0.5=1600ms
- 手指 ID:1小指 2无名指 3中指 4食指 5拇指弯曲 6拇指旋转

首次实机联调必做:先跑 `hand probe` 核对 state 里 name 的格式与 position 量纲,
若与本文件默认值不符,改 NAME_STYLE / POS_MAX 两个常量即可。

2026-08-01 实机联调结论:①②③ 全部核对通过;**控制一律走 service(set_angle_flexible)**——
topic 通道会被 teleop_dispatcher 的持续发布覆盖(它常驻向 ctrl 话题刷屏,外部发几帧
落不到驱动上),只有 service 能真正下发。
"""

from enum import IntEnum

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Finger(IntEnum):
    """手指电机 ID(与 SDK 文档 MotorName 一致)"""
    LITTLE = 1          # 小指
    RING = 2            # 无名指
    MIDDLE = 3          # 中指
    FORE = 4            # 食指
    THUMB_BEND = 5      # 拇指弯曲
    THUMB_ROTATION = 6  # 拇指旋转


FINGER_CN = {
    Finger.LITTLE: "小指", Finger.RING: "无名指", Finger.MIDDLE: "中指",
    Finger.FORE: "食指", Finger.THUMB_BEND: "拇指弯曲", Finger.THUMB_ROTATION: "拇指旋转",
}

# ---- 两个待实机核对的常量 ----
POS_MIN, POS_MAX = 0.0, 1.0   # position 量纲(文档"百分比";service 的 ratio 明确 0~1,topic 按同一约定)
NAME_STYLE = "id"             # JointState.name 填法:"id" -> "1".."6";若 probe 显示是别的新格式在此扩展


def _finger_name(fid: int) -> str:
    if NAME_STYLE == "id":
        return str(fid)
    raise ValueError(f"未知 NAME_STYLE: {NAME_STYLE}")


def _load_srv_type(*candidates):
    """bodyctrl_msgs 只存在于机器人本体,延迟导入;服务类型名大小写以本体为准(文档小写,ROS 惯例大驼峰)"""
    try:
        import bodyctrl_msgs.srv as srv_mod
    except ImportError as e:
        raise ImportError(
            "找不到 bodyctrl_msgs —— 此功能需在 x86 主控上运行(source ~/ros2ws/install/setup.bash)"
        ) from e
    for name in candidates:
        t = getattr(srv_mod, name, None)
        if t is not None:
            return t
    raise ImportError(f"bodyctrl_msgs.srv 中没有 {candidates} 中的任何一个,上机后 ls 本体消息定义核对")


class InspireHand(Node):
    """单手控制节点。双手就建两个实例(left/right)。"""

    def __init__(self, side: str = "right"):
        if side not in ("left", "right"):
            raise ValueError("side 只能是 'left' 或 'right'")
        super().__init__(f"inspire_hand_{side}_client")
        self.side = side
        self._pub = self.create_publisher(JointState, f"/inspire_hand/ctrl/{side}_hand", 10)
        self._sub = self.create_subscription(
            JointState, f"/inspire_hand/state/{side}_hand", self._on_state, 10)
        self._state = None

    # ---------------- 状态 ----------------
    def _on_state(self, msg: JointState):
        self._state = msg

    def wait_state(self, timeout: float = 2.0):
        """阻塞等到一帧手部状态;超时返回 None(手节点没启动/话题不通)。"""
        import time
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._state is not None:
                return self._state
        return None

    def state_dict(self):
        """{Finger: (position, velocity, effort)},没有状态返回 None"""
        if self._state is None:
            return None
        out = {}
        for i, name in enumerate(self._state.name):
            try:
                fid = Finger(int(name))
            except (ValueError, TypeError):
                continue  # name 不是数字 ID —— probe 时会把原始 name 打出来,据此更新 NAME_STYLE
            p = self._state.position[i] if i < len(self._state.position) else float("nan")
            v = self._state.velocity[i] if i < len(self._state.velocity) else float("nan")
            e = self._state.effort[i] if i < len(self._state.effort) else float("nan")
            out[fid] = (p, v, e)
        return out

    # ---------------- 位置控制 ----------------
    def set_positions(self, positions: dict, repeat: int = 3, via: str = "service"):
        """按手指下发张开度。positions: {Finger/int/中文名: 0~1},未列出的手指不动。

        via="service"(默认):走 set_angle_flexible,带 angle_accepted 应答。
            2026-08-01 实测:topic 通道会被 teleop_dispatcher 的持续发布瞬间覆盖,
            发几帧根本落不到驱动上,必须用 service。
        via="topic":直接发 /inspire_hand/ctrl/* 话题(仅在没有 teleop 抢占的环境用)。
        """
        norm = {}
        for k, v in positions.items():
            fid = Finger(_FINGER_ALIASES.get(str(k).lower(), k)) if not isinstance(k, (Finger, int)) else Finger(k)
            norm[fid] = max(POS_MIN, min(POS_MAX, float(v)))
        if via == "service":
            return self.set_angle_service(norm)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        ids = sorted(norm)
        msg.name = [_finger_name(int(f)) for f in ids]
        msg.position = [norm[f] for f in ids]
        for _ in range(repeat):  # 多发几帧防丢
            self._pub.publish(msg)
        return msg

    def set_all(self, ratio: float, **kw):
        return self.set_positions({f: ratio for f in Finger}, **kw)

    def open(self, **kw):
        """全部张开(1.0)"""
        return self.set_all(POS_MAX, **kw)

    def close(self, **kw):
        """全握(0.0)"""
        return self.set_all(POS_MIN, **kw)

    def gesture(self, name: str, **kw):
        from .gestures import GESTURES
        if name not in GESTURES:
            raise KeyError(f"未知手势 '{name}',可选:{sorted(GESTURES)}")
        return self.set_positions(GESTURES[name], **kw)

    # ---------------- service 控制(需本体 bodyctrl_msgs) ----------------
    def _call_srv(self, type_candidates, srv_name: str, fill, timeout: float = 3.0):
        SrvType = _load_srv_type(*type_candidates)
        cli = self.create_client(SrvType, f"/inspire_hand/{srv_name}/{self.side}_hand")
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"服务不可达:/inspire_hand/{srv_name}/{self.side}_hand(手部节点未启动?)")
        req = SrvType.Request()
        fill(req)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done() or fut.result() is None:
            raise RuntimeError(f"服务调用失败/超时:{srv_name}")
        return fut.result()

    def set_angle_service(self, positions: dict, timeout: float = 3.0):
        """service 版角度控制(set_angle_flexible),带 angle_accepted 应答"""
        def fill(req):
            items = sorted(((int(Finger(k)), float(v)) for k, v in positions.items()))
            req.name = [_finger_name(i) for i, _ in items]
            req.angle_ratio = [max(POS_MIN, min(POS_MAX, v)) for _, v in items]
        return self._call_srv(("SetAngleFlexible", "set_angle_flexible"),
                              "set_angle_flexible", fill, timeout)

    def set_speed(self, ratio, timeout: float = 3.0):
        """速度:单值(全部手指)或 {手指: 值}。1=全行程800ms,0.5=1600ms,0.25=3200ms"""
        return self._call_srv(("SetSpeed", "set_speed"), "set_speed",
                              lambda req: _fill_per_finger(req, "speed", ratio, "_ratio"), timeout)

    def set_force(self, ratio, timeout: float = 3.0):
        """力矩:单值或 {手指: 值}。0=0g,1=1000g"""
        return self._call_srv(("SetForce", "set_force"), "set_force",
                              lambda req: _fill_per_finger(req, "force", ratio, "_ratio"), timeout)

    def clear_error(self, timeout: float = 3.0):
        return self._call_srv(("SetClearError", "set_clear_error"), "set_clear_error",
                              lambda req: None, timeout)


def _fill_per_finger(req, prefix: str, ratio, suffix: str):
    """set_speed/set_force 的字段是 speed0_ratio..speed5_ratio(下标=手指ID-1,2026-08-01 实机 srv 定义核对)"""
    values = {f: float(ratio) for f in Finger} if isinstance(ratio, (int, float)) \
        else {Finger(k): float(v) for k, v in ratio.items()}
    for fid, v in values.items():
        field = f"{prefix}{int(fid) - 1}{suffix}"
        if not hasattr(req, field):
            raise AttributeError(f"服务消息没有字段 {field} —— 与文档不符,上机后核对 srv 定义")
        setattr(req, field, max(0.0, min(1.0, v)))


# CLI / 外部调用的别名表(小写匹配)
_FINGER_ALIASES = {
    "1": 1, "little": 1, "小指": 1,
    "2": 2, "ring": 2, "无名指": 2,
    "3": 3, "middle": 3, "中指": 3,
    "4": 4, "fore": 4, "index": 4, "食指": 4,
    "5": 5, "thumb": 5, "thumb_bend": 5, "拇指": 5, "拇指弯曲": 5,
    "6": 6, "thumb_rotation": 6, "thumb_rot": 6, "拇指旋转": 6,
}
