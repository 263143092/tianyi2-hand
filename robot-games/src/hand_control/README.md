# hand_control — 天轶2 因时灵巧手控制包

机器人运动会 · 灵巧手专项赛。封装《Pro版天轶2.0 ROS2 SDK二次开发文档》§5.7 手部接口。

## 接口速查(文档约定)

| 项 | 名称 | 类型 |
|---|---|---|
| 状态 | `/inspire_hand/state/{left,right}_hand` | topic, sensor_msgs/JointState |
| 控制 | `/inspire_hand/ctrl/{left,right}_hand` | topic, sensor_msgs/JointState |
| 角度(带应答) | `/inspire_hand/set_angle_flexible/{side}_hand` | srv, bodyctrl_msgs |
| 力矩 | `/inspire_hand/set_force/{side}_hand` | srv, bodyctrl_msgs |
| 速度 | `/inspire_hand/set_speed/{side}_hand` | srv, bodyctrl_msgs |
| 清错 | `/inspire_hand/set_clear_error/{side}_hand` | srv, bodyctrl_msgs |

- 手指 ID:`1小指 2无名指 3中指 4食指 5拇指弯曲 6拇指旋转`
- **position = 张开度:0 = 握紧,1 = 张开**;force 0~1 = 0~1000g;speed 1 = 全行程 800ms
- topic 控制只依赖 `sensor_msgs`(任何 ROS2 机器都能跑);service 依赖本体 `bodyctrl_msgs`

## 部署到 x86 主控(需 SSH 密码,拿到后执行)

```bash
# 本机(Windows Git Bash)执行,把整个 src 拷过去:
scp -r C:/Users/TONY/Desktop/robot-games/src ubuntu@192.168.41.1:/home/ubuntu/

# 上机器人:
ssh ubuntu@192.168.41.1
cd /home/ubuntu/ros2ws && ln -sf /home/ubuntu/src/hand_control src/   # 或直接把包放进 src
colcon build --packages-select hand_control
source install/setup.bash
```

前提:本体程序在跑(自启动或 `ros2 launch body_control body.launch.py`,SDK 文档 p.7),
即 `/inspire_hand/*` 话题存在(`ros2 topic list | grep inspire` 验证)。

## 首次联调三步(顺序别乱)

```bash
ros2 run hand_control hand -- --side right probe   # ① 看 state 的 name 格式和 position 量纲
ros2 run hand_control hand -- speed 0.5            # ② 先降速,安全
ros2 run hand_control hand -- --side right open    # ③ 张开 → 观察实际动作
ros2 run hand_control hand -- close                #    握紧 → 观察
```

**① 的核对点**(不符就改 `hand_controller.py` 顶部两个常量并回填记忆):
- `name` 字段是 `"1".."6"`?→ 不是的话改 `NAME_STYLE`
- position 范围是 0~1?→ 若是 0~100 或 0~1000,改 `POS_MAX`

## 常用命令

```bash
ros2 run hand_control hand -- gestures            # 列出预设手势
ros2 run hand_control hand -- gesture pinch       # 镊子夹豆捏合(赛项7)
ros2 run hand_control hand -- gesture spoon       # 持勺(赛项2)
ros2 run hand_control hand -- gesture hammer      # 持工具全握(赛项1/4/5/6)
ros2 run hand_control hand -- set fore 0.5 thumb 0.2   # 单指微调(食指0.5 拇指弯曲0.2)
ros2 run hand_control hand -- force 0.8           # 力矩 800g
ros2 run hand_control hand -- clear-error         # 清错
ros2 run hand_control hand -- demo                # 冒烟演示序列
ros2 run hand_control hand -- --side left open    # 左手
```

## 代码里直接用

```python
import rclpy
from hand_control import InspireHand, Finger

rclpy.init()
hand = InspireHand("right")
hand.set_speed(0.5)          # 先降速
hand.gesture("pinch_open")   # 捏持预备
# ... 对准黄豆 ...
hand.gesture("pinch")        # 夹住
```

## 已知待验证项(实机后回填)

1. JointState `name` 字符串格式(当前填 `"1".."6"`)
2. position 量纲 0~1 vs 0~100(当前按 0~1,与 service 的 ratio 约定一致)
3. bodyctrl_msgs 服务类型名大小写(`SetSpeed` vs `set_speed`,代码已做双候选尝试)
4. `gestures.py` 里各手势数值都是经验初值,需实机标定
