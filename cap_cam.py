"""抓一帧摄像头 + 新版青蓝HSV检测叠加(与explore_left.py同款), 保存到 /tmp/bottle_view.jpg | by hppy"""
import rclpy, numpy as np, cv2, time
from sensor_msgs.msg import Image

ROI_X0, ROI_X1 = 0.25, 0.90
ROI_Y0, ROI_Y1 = 0.58, 0.98
BOT_H_LO, BOT_H_HI = 75, 115
BOT_S_LO, BOT_S_HI = 15, 90
BOT_V_LO, BOT_V_HI = 120, 255
MIN_AREA, MIN_ASPECT = 800, 1.15

rclpy.init(); n = rclpy.create_node("cap")
img = []
def cb(m):
    if m.encoding == "rgb8":
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, 3)
        img.append(cv2.cvtColor(arr, cv2.COLOR_RGB2BGR))
    elif m.encoding == "bgr8":
        img.append(np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, 3))
n.create_subscription(Image, "/ob_camera_head/color/image_raw", cb, 10)
t0 = time.time()
while len(img) < 1 and time.time()-t0 < 3:
    rclpy.spin_once(n, timeout_sec=0.2)

if img:
    frame = img[0]; h, w = frame.shape[:2]
    x0, x1 = int(w*ROI_X0), int(w*ROI_X1)
    y0, y1 = int(h*ROI_Y0), int(h*ROI_Y1)
    cv2.rectangle(frame, (x0,y0), (x1,y1), (255,255,0), 1)  # ROI框
    roi = frame[y0:y1, x0:x1]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (BOT_H_LO,BOT_S_LO,BOT_V_LO), (BOT_H_HI,BOT_S_HI,BOT_V_HI))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  np.ones((3,3),np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9,25),np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = False
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA: continue
        bx, by, bw, bh = cv2.boundingRect(c)
        aspect = bh / max(bw,1)
        color = (0,255,0) if aspect >= MIN_ASPECT else (0,165,255)
        cv2.rectangle(frame, (x0+bx,y0+by), (x0+bx+bw,y0+by+bh), color, 2)
        if aspect >= MIN_ASPECT:
            M = cv2.moments(c)
            if M["m00"] > 0:
                cx, cy = int(x0+M["m10"]/M["m00"]), int(y0+M["m01"]/M["m00"])
                cv2.circle(frame, (cx,cy), 6, (0,0,255), -1)
                print(f"✅ 瓶心=({cx},{cy}) area={area:.0f} 纵横比={aspect:.2f} Δ=({cx-547:+d},{cy-624:+d})px")
                found = True
    if not found: print("❌ 未识别到瓶")
    cv2.imwrite("/tmp/bottle_view.jpg", frame)
    print(f"已保存 /tmp/bottle_view.jpg, 尺寸={frame.shape}")
else:
    print("未收到图像")
n.destroy_node(); rclpy.shutdown()
