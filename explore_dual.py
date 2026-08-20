#!/usr/bin/env python3
"""
天轶双臂 YOLOv8 实时跟随分区抓瓶 (左区左手 + 右区右手 + 腰转够瓶) | by hppy
=========================================
- 实时自动跟随: 10Hz 视觉闭环, 挪瓶胳膊当场追过去
- 分区双手: cx<640 左手, cx>=640 右手
- 腰部转身够瓶: 瓶子超出臂展范围自动转腰对准 (偏差>60px触发)
- 丢瓶打断: 前伸过程中瓶子被挪走>120px立即中断, 不空抓
- 全关节联动: 11/21大臂 + 14/24小臂 + 16/26手腕协同运动
=========================================
"""

import rclpy, numpy as np, time, threading, cv2, os
import torch
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState, Image
from bodyctrl_msgs.msg import CmdSetMotorPosition, SetMotorPosition, MotorStatusMsg
from std_msgs.msg import Header
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

LEFT_JOINTS  = [11,12,13,14,15,16,17]
RIGHT_JOINTS = [21,22,23,24,25,26,27]
FINGERS = ["1","2","3","4","5","6"]

# 姿态: PRE收拢抬高 → GRASP伸出抓取
PRE_POSE_L   = {11:-0.45, 12:-0.15, 13:0.0, 14:-1.05, 15:0.0, 16:-0.15, 17:0.0}
GRASP_BASE_L = {11:-0.58, 12:-0.15, 13:0.0, 14:-0.75, 15:0.0, 16:-0.15, 17:0.0}

PRE_POSE_R   = {21:-0.45, 22:0.15,  23:0.0, 24:-1.05, 25:0.0, 26:-0.15, 27:0.0}
GRASP_BASE_R = {21:-0.58, 22:0.15,  23:0.0, 24:-0.75, 25:0.0, 26:-0.15, 27:0.0}

REST_POSE_L  = {11:-0.20, 12:-0.10, 13:0.0, 14:-1.20, 15:0.0, 16:-0.05, 17:0.0}
REST_POSE_R  = {21:-0.20, 22:0.10,  23:0.0, 24:-1.20, 25:0.0, 26:-0.05, 27:0.0}

# 视觉
ROI_X0,ROI_X1=0.15,0.95; ROI_Y0,ROI_Y1=0.30,0.98
BOT_H_LO,BOT_H_HI=0,180; BOT_S_LO,BOT_S_HI=0,40; BOT_V_LO,BOT_V_HI=210,255
MIN_AREA,MAX_AREA=300,12000; MIN_ASPECT=1.05

REF_CX_LEFT=520.0; REF_CX_RIGHT=732.0; REF_CY=624.0

# 关节增益
K11_L=+0.0012; K12_L=-0.0018; K14_L=-0.0018
LIM11_L=(-0.70,-0.40); LIM12_L=(-0.45,0.25); LIM14_L=(-1.10,-0.55); LIM16_L=(-0.30,-0.10)
BACK_11_L,BACK_14_L=+0.06, -0.15

K21_R=+0.0012; K22_R=-0.0018; K24_R=-0.0018
LIM21_R=(-0.70,-0.40); LIM22_R=(-0.25,0.45); LIM24_R=(-1.10,-0.55); LIM26_R=(-0.30,-0.10)
BACK_21_R,BACK_24_R=+0.06, -0.15

# 腰部
WAIST_ID=31; WAIST_LIMIT=(-0.45,0.45)
K_WAIST_P=0.0015
WAIST_THRESHOLD=60   # 像素偏差超过此值触发腰转
WAIST_SETTLE_TIME=2.0 # 腰转后稳定时间

TARGET_SUCCESS=100; MAX_TIME=3600; MON_PORT=8081

YOLO_MODEL = None
try:
    from ultralytics import YOLO
    YOLO_MODEL = YOLO("yolov8n.pt")
    print("✅ YOLOv8")
except Exception as e:
    print(f"⚠️ YOLOv8 不可用({e})，HSV回退")


def clamp(v,lo,hi): return max(lo,min(hi,v))


class ReusableHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


class StreamHandler(BaseHTTPRequestHandler):
    def log_message(self,*a): pass
    def do_GET(self):
        node=self.server.node
        if self.path=="/":
            html=f"""<!doctype html><html><head><meta charset=utf-8>
<title>分区跟随抓瓶</title><style>
body{{margin:0;background:#111;color:#0f0;font-family:monospace;text-align:center}}
h3{{margin:8px}} img{{max-width:98vw;border:1px solid #333}}
</style></head><body><h3>🤖 分区跟随抓瓶 (左/右+腰转)</h3><img src="/stream.mjpg"></body></html>"""
            b=html.encode(); self.send_response(200)
            self.send_header("Content-Type","text/html; charset=utf-8")
            self.send_header("Content-Length",str(len(b))); self.end_headers(); self.wfile.write(b)
        elif self.path=="/stream.mjpg":
            self.send_response(200)
            self.send_header("Content-Type","multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control","no-cache"); self.end_headers()
            try:
                while True:
                    jpg=node.get_jpg()
                    if jpg: self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"+jpg+b"\r\n")
                    else:
                        bm=np.zeros((360,640,3),np.uint8)
                        cv2.putText(bm,"WAIT...",(150,180),cv2.FONT_HERSHEY_SIMPLEX,0.7,(0,255,0),2)
                        _,bj=cv2.imencode(".jpg",bm)
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"+bj.tobytes()+b"\r\n")
                    time.sleep(0.05)
            except: pass


class VisualGrasp(Node):
    def __init__(self):
        super().__init__("explore_dual")
        self.targets = {}; self.targets.update(PRE_POSE_L); self.targets.update(PRE_POSE_R)
        self.ready=False; self.seen=set()
        self.hand_effort={k:0.0 for k in FINGERS}; self.hand_pos={k:1.0 for k in FINGERS}
        self.episode_count=0; self.trial=0; self.start_time=0.0
        self.hand_l=None; self.hand_r=None
        self._running=False; self.latest_img=None
        self._lock=threading.Lock(); self.latest_det=None; self.latest_jpg=None
        self.stage="WAIT"; self.last_ce=0.0; self.last_cp=1.0
        self.waist_target=0.0; self.waist_current=0.0
        self.side="L"

        self.create_subscription(MotorStatusMsg,"/arm/status",self.on_status,10)
        self.create_subscription(JointState,"/inspire_hand/state/left_hand",self.on_hand_l,10)
        self.create_subscription(JointState,"/inspire_hand/state/right_hand",self.on_hand_r,10)
        qos_cam=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE,history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Image,"/ob_camera_head/color/image_raw",self.on_image,qos_cam)
        self.create_subscription(MotorStatusMsg,"/waist/status",self.on_waist_status,10)
        qos_arm=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
        self.arm_pub=self.create_publisher(CmdSetMotorPosition,"/arm/cmd_pos",qos_arm)
        self.waist_pub=self.create_publisher(CmdSetMotorPosition,"/waist/cmd_pos",10)
        self.create_timer(0.02,self.publish_hold)
        self.create_timer(0.10,self.detect_and_servo)

        try:
            srv=ReusableHTTPServer(("0.0.0.0",MON_PORT),StreamHandler); srv.node=self
            threading.Thread(target=srv.serve_forever,daemon=True).start()
            self.get_logger().info(f"🖥️ http://192.168.3.192:{MON_PORT}")
        except Exception as e: self.get_logger().error(f"HTTP: {e}")
        mode="YOLOv8" if YOLO_MODEL else "HSV"
        self.get_logger().info(f"🤖 分区跟随抓瓶({mode}) 左区/右区+腰转")

    # ══════════ 手部 ══════════
    def hand_prepare_open(self,h):
        if h is None: return
        try: h.set_positions({"1":1.00,"2":1.00,"3":1.00,"4":1.00,"5":1.00,"6":0.25})
        except: pass

    def hand_safe_grasp(self,h):
        if h is None: return
        h.set_positions({"1":0.15,"2":0.15,"3":0.15,"4":0.15,"5":1.00,"6":0.25})
        time.sleep(0.4)
        h.set_positions({"1":0.15,"2":0.15,"3":0.15,"4":0.15,"5":0.15,"6":0.25})
        time.sleep(0.3)

    def hand_safe_release(self,h):
        if h is None: return
        try: h.open()
        except: pass
        time.sleep(0.2)
        self.hand_prepare_open(h)

    def active_hand(self):
        return self.hand_l if self.side=="L" else self.hand_r

    # ══════════ 撤退 ══════════
    def retreat(self):
        self.get_logger().info("⬆️ 拔高撤退...")
        self.stage="RETREAT"
        lp={}; lp.update(PRE_POSE_L); lp.update(PRE_POSE_R)
        if self.side=="L": lp[11]=-0.65; lp[16]=-0.20
        else: lp[21]=-0.65; lp[26]=-0.20
        self.targets=lp
        self.hand_safe_release(self.active_hand())
        time.sleep(0.8)
        rp={}; rp.update(PRE_POSE_L); rp.update(PRE_POSE_R)
        self.targets=rp; self.waist_target=0.0
        time.sleep(1.0)
        with self._lock: self.latest_det=None

    # ══════════ 回调 ══════════
    def get_jpg(self):
        with self._lock: return self.latest_jpg

    def get_det(self):
        with self._lock:
            if self.latest_det is None: return None
            if time.time()-self.latest_det[3]>0.3: return None
            return self.latest_det[:3]

    def on_waist_status(self,msg):
        for s in msg.status:
            if s.name==WAIST_ID and s.error!=0: self.get_logger().error(f"⚠️ 腰31 err={s.error}")

    def on_status(self,msg):
        if self.ready: return
        for s in msg.status:
            if (11<=s.name<=17 or 21<=s.name<=27) and s.name not in self.seen: self.seen.add(s.name)
        if len(self.seen)>=14 and not self._running: self._running=True; self._init_and_start()

    def on_hand_l(self,msg):
        if self.side=="L":
            for i,n in enumerate(msg.name):
                if n in FINGERS and i<len(msg.effort): self.hand_effort[n]=msg.effort[i]; self.hand_pos[n]=msg.position[i]

    def on_hand_r(self,msg):
        if self.side=="R":
            for i,n in enumerate(msg.name):
                if n in FINGERS and i<len(msg.effort): self.hand_effort[n]=msg.effort[i]; self.hand_pos[n]=msg.position[i]

    def on_image(self,msg):
        try:
            if msg.encoding=="rgb8":
                a=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.width,3)
                self.latest_img=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
            elif msg.encoding=="bgr8":
                self.latest_img=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.width,3)
        except: pass

    def _init_and_start(self):
        from hand_control import InspireHand
        self.hand_l=InspireHand("left"); self.hand_l.set_speed(1.0); self.hand_l.set_force(0.20)
        self.hand_r=InspireHand("right"); self.hand_r.set_speed(1.0); self.hand_r.set_force(0.20)
        time.sleep(0.3)
        self.hand_safe_release(self.hand_l); self.hand_safe_release(self.hand_r)
        self.ready=True; self.start_time=time.time()
        self.get_logger().info("✅ 双臂就绪")
        self._t=threading.Thread(target=self.run_loop,daemon=True); self._t.start()

    # ══════════ 10Hz 视觉+伺服 ══════════
    def detect_and_servo(self):
        if self.latest_img is None: return
        frame=self.latest_img; h,w=frame.shape[:2]; vis=frame.copy()
        best=None
        if YOLO_MODEL:
            with torch.no_grad(): results=YOLO_MODEL.predict(frame,classes=[39],conf=0.18,verbose=False)
            max_a=0
            for r in results:
                for box in r.boxes:
                    x1,y1,x2,y2=box.xyxy[0].cpu().numpy()
                    area=(x2-x1)*(y2-y1)
                    cv2.rectangle(vis,(int(x1),int(y1)),(int(x2),int(y2)),(0,255,0),2)
                    if area>max_a: max_a=area; cx=(x1+x2)/2; cy=(y1+y2)/2; best=(cx,cy,area)
        else:
            x0,x1=int(w*ROI_X0),int(w*ROI_X1); y0,y1=int(h*ROI_Y0),int(h*ROI_Y1)
            hsv=cv2.cvtColor(frame[y0:y1,x0:x1],cv2.COLOR_BGR2HSV)
            mask=cv2.inRange(hsv,(BOT_H_LO,BOT_S_LO,BOT_V_LO),(BOT_H_HI,BOT_S_HI,BOT_V_HI))
            contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                area=cv2.contourArea(c)
                if area<200: continue
                bx,by,bw,bh=cv2.boundingRect(c); aspect=bh/max(bw,1)
                if (MIN_AREA<=area<=MAX_AREA) and (aspect>=MIN_ASPECT):
                    M=cv2.moments(c)
                    if M["m00"]==0: continue
                    cx,cy=x0+M["m10"]/M["m00"],y0+M["m01"]/M["m00"]
                    if best is None or area>best[2]: best=(cx,cy,area)
        if best:
            cx,cy,area=best
            cv2.drawMarker(vis,(int(cx),int(cy)),(0,0,255),cv2.MARKER_CROSS,24,2)
            with self._lock: self.latest_det=(cx,cy,area,time.time())
            # 分区: 左区左手 / 右区右手
            if self.stage in ("SCAN","WAIST","APPROACH"):
                self.side="L" if cx<640 else "R"
            # 腰部跟随
            if self.stage in ("SCAN","WAIST","APPROACH"):
                ref_c=REF_CX_LEFT if self.side=="L" else REF_CX_RIGHT
                err_x=cx-ref_c
                if abs(err_x)>30: self.waist_target=clamp(-K_WAIST_P*err_x,*WAIST_LIMIT)
            # 逼近阶段更新目标
            if self.stage=="APPROACH":
                self.targets=self.pixel_to_joints(cx,cy,back_off=False)
        else:
            with self._lock: self.latest_det=None
        bar=f"{self.stage} [{self.side}] | ok{self.episode_count}/{self.trial} | ef{self.last_ce:.3f}"
        cv2.rectangle(vis,(0,0),(w,26),(0,0,0),-1)
        cv2.putText(vis,bar,(8,18),cv2.FONT_HERSHEY_SIMPLEX,0.55,(0,255,0),1)
        ok,jpg=cv2.imencode(".jpg",vis,[cv2.IMWRITE_JPEG_QUALITY,70])
        if ok:
            with self._lock: self.latest_jpg=jpg.tobytes()

    # ══════════ 像素→关节 ══════════
    def pixel_to_joints(self,cx,cy,back_off=False):
        pose={}
        if self.side=="L":
            pose.update(REST_POSE_R)
            dcx,dcy=cx-REF_CX_LEFT,cy-REF_CY
            j11=clamp(GRASP_BASE_L[11]+K11_L*dcy+(BACK_11_L if back_off else 0.0),*LIM11_L)
            j12=clamp(GRASP_BASE_L[12]+K12_L*dcx,*LIM12_L)
            j14=clamp(GRASP_BASE_L[14]+K14_L*dcy+(BACK_14_L if back_off else 0.0),*LIM14_L)
            j16=clamp(GRASP_BASE_L[16],*LIM16_L)
            pose.update(GRASP_BASE_L)
            pose[11],pose[12],pose[14],pose[16]=j11,j12,j14,j16
        else:
            pose.update(REST_POSE_L)
            dcx,dcy=cx-REF_CX_RIGHT,cy-REF_CY
            j21=clamp(GRASP_BASE_R[21]+K21_R*dcy+(BACK_21_R if back_off else 0.0),*LIM21_R)
            j22=clamp(GRASP_BASE_R[22]+K22_R*dcx,*LIM22_R)
            j24=clamp(GRASP_BASE_R[24]+K24_R*dcy+(BACK_24_R if back_off else 0.0),*LIM24_R)
            j26=clamp(GRASP_BASE_R[26],*LIM26_R)
            pose.update(GRASP_BASE_R)
            pose[21],pose[22],pose[24],pose[26]=j21,j22,j24,j26
        return pose

    # ══════════ 主循环 ══════════
    def run_loop(self):
        time.sleep(1.0)
        arm_out=False
        while self.ready:
            if self.episode_count>=TARGET_SUCCESS or time.time()-self.start_time>=MAX_TIME: self.stage="DONE"; break
            if arm_out: self.retreat(); arm_out=False

            # 1. 扫描瓶子
            self.stage="SCAN"
            det=None; t0=time.time()
            while time.time()-t0<0.8:
                det=self.get_det()
                if det is not None: break
                time.sleep(0.02)
            if det is None: time.sleep(0.15); continue

            cx,cy=det[0],det[1]
            self.side="L" if cx<640 else "R"
            ref_c=REF_CX_LEFT if self.side=="L" else REF_CX_RIGHT
            err_x=cx-ref_c

            self.trial+=1
            self.get_logger().info(f"\n{'='*48}\n🔍 第{self.trial}次 [{self.side}手] cx={cx:.0f} err={err_x:+.0f}")

            # 2. 如果瓶子太远，腰转
            if abs(err_x)>WAIST_THRESHOLD:
                self.stage="WAIST"
                yaw=clamp(-K_WAIST_P*err_x,*WAIST_LIMIT)
                self.waist_target=yaw
                self.get_logger().info(f"🟡 腰转{yaw:+.2f}rad...")
                time.sleep(WAIST_SETTLE_TIME)
                # 重检测
                det2=None; t0=time.time()
                while time.time()-t0<1.0:
                    det2=self.get_det()
                    if det2 is not None: break
                    time.sleep(0.02)
                if det2 is not None:
                    cx,cy=det2[0],det2[1]
                    self.side="L" if cx<640 else "R"
                    self.get_logger().info(f"🟢 腰转后 cx={cx:.0f}")
                else:
                    self.get_logger().warn("⚠️ 腰转后丢目标"); continue

            arm_out=True

            # 3. 预抓 (后拉对准)
            self.stage="APPROACH"
            self.get_logger().info(f"2/4 [{self.side}手] 预抓对准...")
            self.targets=self.pixel_to_joints(cx,cy,back_off=True)
            time.sleep(0.6)

            # 4. 前伸抓取 (丢瓶打断)
            self.get_logger().info(f"3/4 [{self.side}手] 前伸抓取...")
            ta=time.time(); lx,ly=cx,cy; lost=False
            while time.time()-ta<0.8:
                d=self.get_det()
                if d is not None:
                    if abs(d[0]-lx)>120:
                        self.get_logger().info(f"⚡ 瓶子被挪走({lx:.0f}->{d[0]:.0f})，打断!")
                        lost=True; break
                    lx,ly=d[0],d[1]
                self.targets=self.pixel_to_joints(lx,ly,back_off=False)
                time.sleep(0.05)
            if lost: continue

            # 5. 包握
            self.stage="GRASP"
            self.get_logger().info(f"4/4 [{self.side}手] 包握...")
            self.hand_safe_grasp(self.active_hand())
            time.sleep(0.5)

            # 6. 判定
            self.stage="JUDGE"
            time.sleep(0.3)
            ce=np.mean([self.hand_effort[f] for f in ["1","2","3","4"]])
            cp=np.mean([self.hand_pos[f] for f in ["1","2","3","4"]])
            self.last_ce,self.last_cp=ce,cp
            if 0.08<=cp<=0.65 and ce>=0.085:
                self.episode_count+=1
                joints=LEFT_JOINTS if self.side=="L" else RIGHT_JOINTS
                data={f"arm_{j}":np.float32(self.targets.get(j,0.0)) for j in joints}
                np.savez(f"/home/ubuntu/hand_pkgs/success_{self.episode_count:03d}.npz",**data)
                self.get_logger().info(f"🎉 成功({self.episode_count}/{self.trial}) ef={ce:.3f} cp={cp:.3f}")
            else:
                self.get_logger().info(f"❌ 未达标 ef={ce:.3f} cp={cp:.3f}")

    # ══════════ 50Hz 发布 ══════════
    def publish_hold(self):
        if not self.ready: return
        now=self.get_clock().now().to_msg()
        arm_msg=CmdSetMotorPosition(); arm_msg.header.stamp=now
        for jid in LEFT_JOINTS:
            c=SetMotorPosition(); c.name=jid
            c.pos=float(self.targets.get(jid,PRE_POSE_L.get(jid,0.0)))
            c.spd=20.0 if jid<=14 else 15.0; c.cur=12.0
            arm_msg.cmds.append(c)
        for jid in RIGHT_JOINTS:
            c=SetMotorPosition(); c.name=jid
            c.pos=float(self.targets.get(jid,PRE_POSE_R.get(jid,0.0)))
            c.spd=20.0 if jid<=24 else 15.0; c.cur=12.0
            arm_msg.cmds.append(c)
        self.arm_pub.publish(arm_msg)
        MAX_STEP=0.003
        diff=self.waist_target-self.waist_current
        if abs(diff)>MAX_STEP: self.waist_current+=np.sign(diff)*MAX_STEP
        else: self.waist_current=self.waist_target
        wm=CmdSetMotorPosition(); wm.header.stamp=now
        cw=SetMotorPosition(); cw.name=WAIST_ID
        cw.pos=float(clamp(self.waist_current,*WAIST_LIMIT))
        cw.spd=2.0; cw.cur=15.0
        wm.cmds.append(cw)
        self.waist_pub.publish(wm)


def main():
    rclpy.init(); n=VisualGrasp()
    executor=MultiThreadedExecutor(); executor.add_node(n)
    try: executor.spin()
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.ok() and rclpy.shutdown()

if __name__=="__main__": main()
