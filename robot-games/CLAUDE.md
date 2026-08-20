# 机器人运动会 · 灵巧手专项赛 备战项目

> 本文件是项目记忆:Claude Code 在此目录启动时自动加载。
> 创建于 2026-07-31。随时对我说"把 XXX 记到项目记忆里"即可更新。

## 项目概述
- 赛事:机器人运动会 · **灵巧手专项赛**
- 平台:**天轶2(tianyi2)人形机器人**,ROS 2,双手各一五指灵巧手(拇指/食指/中指/无名指/小指,各2指节),带头部云台相机
- 机器人 URDF:`D:\jingsai\tianyi2_urdf-tianyi2.0`(含 `display_with_hands.launch.py`)
- 规则文档出处:`D:\jingsai\微信图片_20260730222600_380_30.jpg`(规则手册 pp.166–172 截图)
- 关键日期:(待补充:比赛时间 / 检录节点)

## 比赛规则要点(4.2 / 4.3)

### 场地
5m×5m 场地,内设 4 个操作区,每区一张工作台(1.2m×0.8m×0.75m)。裁判发令后各队同时开始,须在各自操作区内完成任务,不得进入他区或干扰其他机器人。

### 8 个赛项(每项限时 5 分钟,每赛项仅一次机会)
| # | 赛项 | 任务 | 有效判定 | 成绩 |
|---|------|------|----------|------|
| 1 | 电动工具装配 | 电动螺丝刀将 M3×5 螺丝拧入预制孔钢板 | 拧入到位、不歪斜、不损坏孔 | 5分钟有效数量 |
| 2 | 粉末称量 | 勺子舀食盐至电子秤称量盘 | 达 20.0g±0.5g(超出可倒回,计时不停) | 完成用时 |
| 3 | 积木搭建 | 按样例(塔形)逐层堆叠积木 | 边线基本对齐、不倒塌/倾斜/滑移(塌了可重建,计时不停) | 完成用时 |
| 4 | 钉钉固定 | 锤子将圆钉(≤3cm)钉入软木板预设点 | 完全钉入、钉帽不凸出、未弯折 | 5分钟有效数量 |
| 5 | 开瓶撬盖 | 开瓶器撬除玻璃瓶瓶盖 | 瓶盖完全脱离、瓶身未破损未倾倒(扶起可继续) | 5分钟有效数量 |
| 6 | 拆箱拆包 | 美工刀划开快递箱胶带,取出填充物及物品 | 物品无损坏、纸箱无明显破损 | 5分钟有效数量 |
| 7 | 镊子夹豆 | 医用镊子将黄豆逐个夹到另一侧空容器 | 落入目标容器且未洒落 | 5分钟有效数量 |
| 8 | 线缆连接 | 识别拾取桌面 USB/Type-C 等插头线缆,插入对应接口 | 插头插入对应接口 | 5分钟有效数量 |

### 成绩与权重(关键!)
- 数量类赛项(1/4/5/6/7/8):有效数量多名次靠前;并列且影响排名时加时赛,比完成同等数量的用时
- 时间类赛项(2/3):用时短者靠前,未达目标无成绩
- **全自主权重系数 = 1;遥控权重系数 = 0.5** —— 全自主成绩翻倍,遥控直接腰斩
- 赛前检录时须选定**自主或遥控**一种方式,比赛中不允许切换
- 物品损坏、工具使用不规范、任务对象掉落无法恢复、偏离操作区、人工违规干预 → 裁判判该次无效或扣成绩

## 物理环境配置清单(表52,训练场复刻用)
| # | 名称 | 规格 |
|---|------|------|
| 1 | 电动螺丝刀 | 充电式手持,支持正反转向,约 182×35×32mm |
| 2 | 标准螺丝 | 不锈钢杯头内六角,M3×5 |
| 3 | 预制螺丝孔板 | 定制钢板,预留螺丝孔位 |
| 4 | 勺子 | ABS 量勺约 32g,多克重规格(15/10/5/2.5/1g) |
| 5 | 粉末容器 | 塑料,100×100×40mm |
| 6 | 粉末 | 食盐颗粒 |
| 7 | 电子克重秤 | 小型,175×135mm |
| 8 | 称量盘 | 一次性塑料培养皿,Φ115×20mm |
| 9 | 积木 | 方块形等,塔形样例 |
| 10 | 锤子 | 木柄羊角锤,总长 325mm,锤头长 145mm、Φ35mm,净重 670g |
| 11 | 标准圆钉 | 不锈钢,总长 30mm,头 Φ4.5mm,杆 Φ2mm |
| 12 | 软木板 | 600×1000×40mm |
| 13 | 开瓶器 | 加长款,97×35mm |
| 14 | 玻璃瓶(含瓶盖) | 高 250mm,底部 Φ60mm |
| 15 | 美工刀 | 裁纸刀,105×23mm |
| 16 | 快递纸箱 | 小号特硬,175×95×115mm |
| 17 | 填充物 | EPE 珍珠棉板,定制尺寸 |
| 18 | 气泡填充袋 | 150×100mm |
| 19 | 医用镊子 | 弯头,长 160mm |
| 20 | 夹豆容器 | 一次性塑料培养皿,Φ115×20mm |
| 21 | 黄豆 | 小黄豆,Φ约 5mm |
| 22 | 工作台 | 长方形桌台,约 120×80×75cm |
| 23 | 插头 | 常规插头 |
| 24 | 线缆 | USB、Type-C 线缆 |

## 机器人网络与接入(实测,2026-07-31)
机器人有**两套物理隔离的网络**,接入方式完全不同:

| 网络 | 设备 | 电脑侧配置 | 访问方式 |
|------|------|-----------|---------|
| 思岚底盘网 | 思岚底盘 `192.168.11.1` | DHCP 自动获取(会分到 192.168.11.1xx) | 浏览器 `http://192.168.11.1/`(80 端口,Slamware Administration 状态页);HTTP API `:1448` |
| 主控调试网 | 运控 x86 = `192.168.41.1`,Orin = `192.168.41.2` | **手动静态 IP** 192.168.41.xx/255.255.255.0,网关留空 | `ssh ubuntu@192.168.41.1`(运控)/ `ssh nvidia@192.168.41.2`(Orin);**Web 控制台 `http://192.168.41.1:8080/`**(厂商官方状态页,实测常开) |

- **x86 的 8080 Web 控制台(2026-08-01 实测)**:纯 HTTP 的 Vue SPA,数据走 `ws://192.168.41.1:7123/status`(protobuf,proto 命名空间 com.xhumanoid);功能=状态监控 / WiFi 配置 / 诊断 / 日志 / OTA 升级。**浏览器必须显式输入 `http://` 前缀**——Edge 默认"自动升级 HTTPS",裸输 IP 会报 ERR_SSL_PROTOCOL_ERROR

- 主控调试网入口 = 机器人背后的以太网口;**实测同一个物理口两个网段都通(内部交换机),不用换口,设静态 IP 即可直达主控**(2026-08-01 实测,ping 41.1/41.2 均通,SSH 22 通)
- 切静态 IP(管理员,有现成脚本):`tools/set-ip-41.ps1`(设 192.168.41.100/24);调完改回:`tools/set-ip-dhcp.ps1`。注意 ps1 里别写中文注释(PS5.1 按 GBK 解析无 BOM 的 UTF-8 会炸),日志落在 tools/*.log
- **8080 Web 服务定位**:就在运控 x86 上且常开,不是现场临时服务(此前在 11 网段扫不到是网段隔离所致);Edge 访问必须带 `http://` 前缀(自动 HTTPS 会报 ERR_SSL_PROTOCOL_ERROR);网络变了跑 `tools/robot-net-scan.sh` 自动探测当前网段服务
- SDK 文档(`D:\jingsai\Pro版天轶2.0 ROS2 SDK二次开发文档.pdf`,42 页)已提取纯文本到 `docs/sdk-doc-extract.txt`,查命令/配置直接 grep 它
- Wi-Fi 配法:SSH 进主控后 `sudo nmcli device wifi connect 'SSID' password '密码'`(SDK 文档 p.7)
- **SSH 密码(厂商提供,2026-08-01 实测登录成功)**:运控 x86 `ubuntu@192.168.41.1` 密码 `123`;Orin `nvidia@192.168.41.2` 密码 `nvidia`。两台主机密钥已写入本机 known_hosts,直接 ssh 即可
- 免密交互技巧(本机 Git Bash 无 sshpass):写 `/tmp/askpass-*.sh` 输出密码,然后 `SSH_ASKPASS=/tmp/askpass-x.sh SSH_ASKPASS_REQUIRE=force DISPLAY=:0 ssh -o PreferredAuthentications=password -o PubkeyAuthentication=no user@host "cmd"` 即可非交互执行

## 主控软件环境(2026-08-01 SSH 实测)
- 两台均 **ROS 2 Humble**;厂商包为二进制安装,在 `~/ros2ws/install/`(无 src);msg 定义浏览:`/home/ubuntu/ros2ws/install/bodyctrl_msgs/share/bodyctrl_msgs`
- **查话题前必须 `source /home/ubuntu/data/param/ros2_setup.bash`**(链 source humble + 从 ros2_config.txt export 环境变量);不 source 直接 `ros2 topic list` = 0 条(踩过)
- x86 常驻(开机自启,root):proc_manager(本体程序启动器,管所有本体软硬件)、chassis_control、diagnose、xsys、bluetooth、audio 全家桶、usb_sbus、**teleop_dispatcher(遥控调度)**、powerboard、record_bag、OTA/cloud_upgrade
- Orin:lyre(chat.launch.py 语音交互)、audio_container、orbbec_camera_ros2(深度相机)、webrtc_server
- **灵巧手驱动(body_control)不是常驻**:只开机未按 A 键自检时,inspire 四个话题存在(类型实测 = sensor_msgs/msg/JointState,与 SDK 文档一致)但 state 无发布者、ctrl 无订阅者、**无 inspire service**——进 Ready 后驱动才拉起
- 启动流程(SDK p.6):总开关→开机键→旋出急停→(自启动默认开)**遥控器 F 拨杆中挡 + 按 A 键自检**→状态灯蓝绿常亮 = Ready 可操作;手动调试(慎用,停掉本体全部功能):`sudo systemctl stop proc_manager.service` 然后 `cd ~/ros2ws && source install/setup.bash && ros2 launch body_control body.launch.py`
- 其余有用话题:`/arm/cmd_pos` `/arm/status` `/head/*` `/waist/*` `/leg/*` `/cmd_vel` `/robot_pose` `/imu/status` `/sbus_data`(遥控接收机) `/power/battery/status` `/restart_ec_slave`;对外接口 `/external_node/operation_command` `/external_node/operation_completed`

## 遥操作体系(2026-08-01 逆向+实测)
- **teleop_dispatcher = `/etc/teleop_robot/teleop_dispatcher.bin`**(Nuitka 编译的 Python,root,systemd `teleop_robot.service` 常驻,独立于 proc_manager);自带 install/ 与 **`robot_default_action/` 演示动作库**(wave/hello/shake_hand/good×3/tianyi_dance,100Hz 全身 JSON)
- **启动编排 = proc_manager JSON**(`proc_manager_ty2.0_pro.json`):A 键按下(OnJoyButtonPressed)→ 拉起 body_control = SDK 文档说的"A 键自检";灯语/音效也在此编排;48V 掉电自动停 body_control+motion
- **遥控器通道实测映射**(`/sbus_data` = sensor_msgs/Joy,12 轴):
  ch0=右摇杆左右 ch1=右摇杆上下 ch2=左摇杆上下 ch3=左摇杆左右(标准 Mode2,左上下=油门无回中);ch4-7 无实体旋钮;**ch8/9/10/11 = A/B/C/D 按键**(按下=+1,松开=-1)
- **按键事件 `/sbus_data/event`**(bodyctrl_msgs/SbusData,KEY 码 SDK §5.12 有全表):A/B/C/D 按下抬起 + E/F 上中下 + G/H 左中右;**NONE->NONE 是高频心跳帧,订阅时务必过滤**
- **厂商按键功能(符号表逆向+实测)**:A=自检启动;B=连按切换演示动作;C=语音交互开关(SDK §5.9.2.1);**D=手部张开(实测按下→左手 0.1→1.0 全开,约0.5s;右手是否同动未验证;无对应"收拢"键)**;E/F/H=遥操作模式选择(a_last_efh_state);另有"packaging 打包姿态"全身预设(头/双臂/腿/腰/手全套,触发键未明,**比赛中要防误触**)
- **测绘工具**:`src/hand_control/tools/sbus_mapper.py`(部署在 ~/hand_pkgs;打印通道变化/事件/手部联动,自带节流)

## 灵巧手接口要点(SDK 文档 §5.7,实测前以文档为准)
- 手 = **因时(Inspire)五指灵巧手**,ID:`1小指 2无名指 3中指 4食指 5拇指弯曲 6拇指旋转`
- 状态 `/inspire_hand/state/{left,right}_hand`、控制 `/inspire_hand/ctrl/{side}_hand`(均 sensor_msgs/JointState)
- **position = 张开度:0=握紧,1=张开**;force 0~1=0~1000g;speed 1=全行程800ms(0.5→1600ms)
- service(bodyctrl_msgs):`set_angle_flexible` / `set_force` / `set_speed` / `set_clear_error`(挂在 `/inspire_hand/.../{side}_hand`)
- **控制包已建:`src/hand_control/`**(封装+CLI+赛项手势库,见包内 README);**实机验证全部通过(2026-08-01)**:①name=['1'..'6']字符串 ✓ ②position 0~1 张开度 ✓ ③srv=bodyctrl_msgs/srv/ 大驼峰 ✓ ④probe 双手读写正常 ✓
- **控制必须走 service(set_angle_flexible),不能走 ctrl 话题**(2026-08-01 实测):teleop_dispatcher 常驻向 `/inspire_hand/ctrl/*` 持续发布(2 个 publisher),外部发几帧会被瞬间覆盖,落不到驱动;service 有 `angle_accepted` 应答且确实动。包内 `set_positions` 已默认 via="service"
- **实机 srv 字段定义(已核对,~/ros2ws/install/bodyctrl_msgs/share/bodyctrl_msgs/srv/)**:SetSpeed/SetForce 字段=`speed0_ratio..speed5_ratio`(**全小写**,下标=手指ID-1);SetAngleFlexible=`string[] name + float32[] angle_ratio → bool angle_accepted`;SetClearError 空请求→`bool setclear_error_accepted`。另有 GetAngleAct/GetForceAct/GetStatus/SetGestureForceCalibration 可用
- **部署方式**:tar 直传 `~/hand_pkgs/hand_control/`(纯 Python 免编译);运行=`source data/param/ros2_setup.bash && source ~/ros2ws/install/setup.bash && PYTHONPATH=/home/ubuntu/hand_pkgs:$PYTHONPATH python3 -m hand_control.hand_cli --side right probe`。**坑:PYTHONPATH 必须用 `: $PYTHONPATH` 追加,直接赋值会盖掉 rclpy**
- 另有:六维力 `/arm_6dof_{left,right}`(geometry_msgs/WrenchStamped,100Hz)——后期抓取力反馈可用

## 参赛策略(已定):遥操作稳下限,自主争上限
- ✅ 已确认规则:**自主/遥控检录时一次选定,全场 8 赛项统一,不可混搭**(2026-07-31)
- 决策规则:选自主 ⟺ 自主预期总分 ≥ 遥控总分×0.5;**翻转条件 = 自主稳定覆盖 ≥6 赛项且单项 ≥ 遥控 50%**
- 默认路径:**全场遥控**(8 项全通保下限);自主练到达标再翻转
- 能力建设优先级:自主一期=积木搭建、镊子夹豆;二期=线缆连接、电动工具装配;暂缓(遥控强练)=粉末称量、钉钉、开瓶、拆箱
- 详见 `docs/strategy.md`;URDF 解析见 `docs/urdf-tianyi2-analysis.md`
- 进度:24 项物料已下单待到货;仿真暂缓;当前最高优先=遥操作系统搭建

## 工作流(记忆集合体接入,每次照做)
1. 开发/训练一律从桌面「机器人运动会.bat」进场 → 自动加载全部项目记忆
2. 代码/标定/赛项配置放项目目录(src/,待建)
3. 训练数据、实测成绩、参数随时让 Claude 回填本文件与 strategy.md;**长期约定:所有有用的信息(网络拓扑、实测发现、命令、坑)都主动存进记忆,不用等吩咐**(2026-07-31 定)
4. 比赛日:启动器进场,按 docs/strategy.md 决策矩阵与 checklist 执行

## 工作日志
- 2026-07-31:项目初始化;录入 8 赛项规则、成绩权重、24 项物料清单;完成 URDF 解析(docs/urdf-tianyi2-analysis.md);制定「遥操作保底+自主争上限」策略;**确认自主/遥控全场统一**,策略按此重构(v2);24 项物料已下单待到货;仿真暂缓
- 2026-07-31:**首次实机接线**。查清机器人双网段拓扑(11=思岚底盘 Web/API,41=主控 SSH,见「机器人网络与接入」);SDK PDF 全文提取为 docs/sdk-doc-extract.txt;新建 tools/robot-net-scan.sh 现场网络探测脚本
- 2026-08-01:**打通主控链路**。同一物理口双网段直连(无需换口);静态 IP 脚本 tools/set-ip-41.ps1(恢复用 set-ip-dhcp.ps1;ps1 不可含中文注释);ping 通 41.1/41.2、SSH 22 均开、known_hosts 已写入;**发现厂商 Web 控制台 http://192.168.41.1:8080/(状态/WiFi/诊断/日志/OTA,数据走 ws:7123)**;**SSH 密码文档无记载,待厂商提供**
- 2026-08-01:**手部控制包建成** `src/hand_control/`。从 SDK 文档挖出手=因时灵巧手及全套 topic/srv 接口(见「灵巧手接口要点」);实现 InspireHand 封装 + CLI(probe/open/close/gesture/set/speed/force/clear-error/demo)+ 按 8 赛项设计的手势库(pinch/spoon/hammer/plug 等);语法检查通过,**待 SSH 密码到手后部署实机联调**
- 2026-08-01:**SSH 密码到手,主控全链路打通**。ubuntu@41.1/`123`、nvidia@41.2/`nvidia` 均实测登录成功(x86=Ubuntu 22.04,Orin=Tegra aarch64,均 ROS 2 Humble);免密脚本技巧=SSH_ASKPASS(见「机器人网络与接入」)。实测:proc_manager 等常驻进程在跑、inspire 四话题在线但**手部驱动未起**(state 无发布者/无 service)——机器人已通电但未按 A 键自检进 Ready;确认 ros2 命令前必须 source `data/param/ros2_setup.bash`;摸清开机→A 键自检→Ready 启动流程(见「主控软件环境」)。**下一步:现场按 A 键进 Ready → 部署 hand_control 联调**
- 2026-08-01:**A 键自检进 Ready,hand_control 实机联调首战告捷**。自检后 body_container/bodyctrl_component 节点拉起,10 个 inspire 服务全部上线(比文档多 get_angle/get_error/get_force/get_status/set_gesture_force_calibration);**四项待验证全过**(name 格式/position 量纲/srv 大驼峰/probe 通信);核对 srv 字段定义发现 set_speed/set_force 字段是全小写 `speed0_ratio`(修掉包内 `_Ratio` 大小写 bug);tar 部署到 `~/hand_pkgs`,双手 probe 成功(自检后初始姿态:四指 0.0 握拳、拇指弯曲 0.09、拇指旋转 0.98,effort 基线 ~0.2)
- 2026-08-01:**首次程控运动成功**。限速 set_speed 0.3 后 service 通道食指半开到位(0.507);发现 ctrl 话题被 teleop_dispatcher 抢占(它有 publisher 持续在线,外部发几帧会被覆盖;驱动其实订阅了 ctrl,但抢不过)——**控制必须走 service**(包已改默认);右手 open→close→open 冒烟序列通过,全行程位置反馈 0↔1 准确,到位后 effort 自动回落
- 2026-08-01:**遥控↔手关联侦察完成**。两轮 sbus 测绘摸清 12 轴映射(ch0-3 摇杆/ch8-11 按键/ch4-7 无实体);挖出 teleop_dispatcher 真身(/etc/teleop_robot/,含演示动作库与 packaging 全身姿态);厂商按键占用:A/B/C/D/E/F/H 有主,**G 拨轮空闲**(详见「遥操作体系」);方案定为自建 teleop_hand_bridge,走 event 边沿触发 + service 下发,与厂商 dispatcher 共存
