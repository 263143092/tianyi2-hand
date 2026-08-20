# 天轶2 人形机器人 · 机器人运动会灵巧手专项赛

> 2026 机器人运动会 · 灵巧手专项赛备战代码库。双五指控臂人形机器人，遥操作保下限、自主争上限。

## 硬件平台

| 部件 | 参数 |
|------|------|
| 机器人 | 天轶2（Tianyi 2.0 Pro），整机 35 自由度 |
| 灵巧手 | 因时 RH56 ×2（双手，5 指各 2 指节） |
| 视觉 | 头部云台相机 + USB 相机（YOLOv8 目标检测） |
| 主控 | X86（ROS 2，`ubuntu@192.168.3.192`）+ Jetson Orin（视觉推理，`nvidia@192.168.3.193`） |
| 通信 | 双臂 Modbus 驱动（15A/12A 安全限流）+ SSH 远程部署 |

## 赛项（8 项，每项 5 分钟）

电动工具装配、粉末称量、积木搭建、钉钉固定、开瓶撬盖、拆箱拆包、镊子夹豆等。场地 5m×5m，操作台 1.2m×0.8m×0.75m。

策略文档见 [`robot-games/docs/strategy.md`](robot-games/docs/strategy.md)：**全场遥操作保底，自主动作稳定覆盖 ≥6 赛项才切换全自主**（自主成绩 ×1.0，遥控 ×0.5）。

## 目录结构

```
├── ik_solver.py            # 双臂 IK 求解器（基于 URDF + Pinocchio 4.0）
├── explore_left.py         # 左臂 YOLOv8 视觉抓瓶演示（全联动 + 放回高度平齐）
├── explore_dual.py         # 双臂协同版本
├── teleop_arm.py           # 双臂遥操作（systemd 服务 arm-teleop.service）
├── train_hand_only.py      # 勺柄抓取自学习训练（贝叶斯优化，灵巧手手势搜索）
├── train_remote.py         # 远程训练版（Mac 优化引擎 + X86 ROS2 执行）
├── train_spoon_grasp.py    # 粉末称量赛项：11cm 勺子抓取
├── grasp_eval.py           # 抓取质量评估
├── run_hand.py             # 灵巧手检查/控制
├── check_arm.py            # 单臂状态检查
├── cap_cam.py              # 相机采集
├── record_left.py          # 左臂动作录制
├── test_sensors.py         # 传感器测试
├── test_waist.py           # 腰部关节测试
├── you.py / zuo.py         # 右臂 / 左臂调试脚本
├── deploy.py               # 一键部署脚本到机器人
├── ssh_test.py             # 双机 SSH 连通性测试
├── 右臂 / 左臂 / 瓶子抓抓    # 调试笔记
└── robot-games/            # 赛项框架：hand_control 手势库 + 策略文档
```

## 依赖安装

```bash
# 灵巧手 Python SDK（MIT 协议，第三方开源）
pip install git+https://github.com/WiseZenn/pyrh56

# 其余
pip install numpy opencv-python onnxruntime pinocchio

# ROS 2 环境由机器人端提供（ros2ws + data/param/ros2_setup.bash）
```

## 快速开始

```bash
# 1. 测试与机器人的连接（凭据走环境变量，见下方安全说明）
export X86_PASSWORD=你的密码 ORIN_PASSWORD=你的密码
python3 ssh_test.py

# 2. 部署遥操作服务
export ROBOT_SUDO_PASSWORD=你的sudo密码
python3 deploy.py

# 3. 视觉抓瓶演示（在机器人端）
python3 explore_left.py
```

## 安全说明

- 所有 SSH/凭据通过**环境变量**提供（`X86_PASSWORD`、`ORIN_PASSWORD`、`ROBOT_SUDO_PASSWORD`），代码中不包含密码。
- 本项目不含 `ssh_askpass` 脚本（原脚本含明文密码，请自行创建并加入 `.gitignore`）。
- 厂商 SDK 文档、比赛规则手册等版权文件不入库。

## License

[Apache-2.0](LICENSE) © 2026 hppy

第三方组件按其自身协议授权：`pyrh56`（MIT, © WiseZenn）。
