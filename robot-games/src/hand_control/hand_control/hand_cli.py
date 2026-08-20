"""hand_control 命令行入口。

在 x86 主控上:
  ros2 run hand_control hand -- --side right probe
  ros2 run hand_control hand -- open
  ros2 run hand_control hand -- gesture pinch
  ros2 run hand_control hand -- set fore 0.5 thumb_bend 0.2
  ros2 run hand_control hand -- speed 0.5
  ros2 run hand_control hand -- force 0.8
  ros2 run hand_control hand -- clear-error
  ros2 run hand_control hand -- demo
(ros2 run 的参数习惯要带 `--`;也可以直接 python3 -m hand_control.hand_cli)
"""

import argparse
import sys
import time

import rclpy

from .hand_controller import InspireHand, Finger, FINGER_CN, _FINGER_ALIASES
from .gestures import GESTURES


def _parse_finger(tok: str) -> Finger:
    key = tok.strip().lower()
    if key in _FINGER_ALIASES:
        return Finger(_FINGER_ALIASES[key])
    raise argparse.ArgumentTypeError(
        f"未知手指 '{tok}',可用:1-6 / little ring middle fore thumb thumb_rotation / 中文名")


def _print_state(hand: InspireHand):
    st = hand.wait_state(timeout=3.0)
    if st is None:
        print(f"[{hand.side}] 3 秒没等到 /inspire_hand/state/{hand.side}_hand —— 手部节点在跑吗?")
        return False
    print(f"[{hand.side}] 原始 name 字段:{list(st.name)}  (首次联调请核对这个格式)")
    print(f"{'手指':<6}{'position(张开)':>16}{'velocity':>10}{'effort':>10}")
    d = hand.state_dict()
    for fid in Finger:
        if fid in d:
            p, v, e = d[fid]
            print(f"{FINGER_CN[fid]:<8}{p:>14.3f}{v:>10.3f}{e:>10.3f}")
    return True


def cmd_probe(hand, _args):
    return 0 if _print_state(hand) else 1


def cmd_open(hand, _args):
    hand.open(); print(f"[{hand.side}] → 全张开"); return 0


def cmd_close(hand, _args):
    hand.close(); print(f"[{hand.side}] → 全握"); return 0


def cmd_gesture(hand, args):
    hand.gesture(args.name); print(f"[{hand.side}] → 手势 {args.name}"); return 0


def cmd_gestures(hand, _args):
    print("可选手势:"); [print(f"  {k}") for k in sorted(GESTURES)]; return 0


def cmd_set(hand, args):
    pairs = args.pairs
    if len(pairs) % 2 != 0:
        print("set 需要成对的 <手指> <0~1>"); return 2
    pos = {}
    for i in range(0, len(pairs), 2):
        fid = _parse_finger(pairs[i])
        pos[fid] = float(pairs[i + 1])
    hand.set_positions(pos)
    print(f"[{hand.side}] → " + ", ".join(f"{FINGER_CN[f]}={v}" for f, v in sorted(pos.items())))
    return 0


def cmd_angle(hand, args):
    pos = {}
    for i in range(0, len(args.pairs), 2):
        pos[_parse_finger(args.pairs[i])] = float(args.pairs[i + 1])
    resp = hand.set_angle_service(pos)
    ok = getattr(resp, "angle_accepted", None)
    print(f"set_angle_flexible 应答: angle_accepted={ok}")
    return 0 if ok else 1


def cmd_speed(hand, args):
    resp = hand.set_speed(args.value)
    ok = getattr(resp, "speed_accepted", None)
    print(f"set_speed({args.value}) 应答: speed_accepted={ok}")
    return 0 if ok else 1


def cmd_force(hand, args):
    resp = hand.set_force(args.value)
    ok = getattr(resp, "force_accepted", None)
    print(f"set_force({args.value}) 应答: force_accepted={ok}")
    return 0 if ok else 1


def cmd_clear_error(hand, _args):
    resp = hand.clear_error()
    ok = getattr(resp, "setclear_error_accepted", None)
    print(f"set_clear_error 应答: setclear_error_accepted={ok}")
    return 0 if ok else 1


def cmd_demo(hand, _args):
    """首次上机冒烟测试:慢速过一遍常用手势"""
    seq = ["open", "fist", "pinch", "pinch_open", "point", "spoon", "hammer", "open"]
    print(f"[{hand.side}] 演示序列:{' → '.join(seq)}")
    for g in seq:
        print(f"  ▶ {g}")
        hand.gesture(g)
        time.sleep(1.5)
    print("演示完成")
    return 0


def build_parser():
    p = argparse.ArgumentParser(prog="hand", description="因时灵巧手控制(天轶2)")
    p.add_argument("--side", choices=["left", "right"], default="right", help="哪只手(默认 right)")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("probe", help="打印当前手部状态(首次联调先跑这个)").set_defaults(fn=cmd_probe)
    sub.add_parser("open", help="全部张开").set_defaults(fn=cmd_open)
    sub.add_parser("close", help="全握").set_defaults(fn=cmd_close)
    g = sub.add_parser("gesture", help="执行预设手势"); g.add_argument("name"); g.set_defaults(fn=cmd_gesture)
    sub.add_parser("gestures", help="列出所有预设手势").set_defaults(fn=cmd_gestures)
    s = sub.add_parser("set", help="按手指设张开度: set fore 0.5 thumb 0.2")
    s.add_argument("pairs", nargs="+"); s.set_defaults(fn=cmd_set)
    a = sub.add_parser("angle", help="service 版角度控制(带应答): angle fore 0.5")
    a.add_argument("pairs", nargs="+"); a.set_defaults(fn=cmd_angle)
    sp = sub.add_parser("speed", help="设速度 0~1(1=全行程800ms)"); sp.add_argument("value", type=float); sp.set_defaults(fn=cmd_speed)
    fo = sub.add_parser("force", help="设力矩 0~1(1=1000g)"); fo.add_argument("value", type=float); fo.set_defaults(fn=cmd_force)
    sub.add_parser("clear-error", help="清除手指错误").set_defaults(fn=cmd_clear_error)
    sub.add_parser("demo", help="手势演示序列(冒烟测试)").set_defaults(fn=cmd_demo)
    return p


def main():
    args = build_parser().parse_args()
    rclpy.init()
    hand = InspireHand(args.side)
    try:
        rc = args.fn(hand, args)
        # topic 类命令发出后转一会,保证消息真正发出去
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            rclpy.spin_once(hand, timeout_sec=0.05)
    except KeyboardInterrupt:
        rc = 130
    except Exception as e:
        print(f"错误:{e}", file=sys.stderr)
        rc = 1
    finally:
        hand.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
