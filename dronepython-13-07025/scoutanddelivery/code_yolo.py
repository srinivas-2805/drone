import time
import math
import cv2
import firebase_admin
from firebase_admin import credentials, db
from ultralytics import YOLO
from datetime import datetime
from pymavlink import mavutil

import os
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp"



# =====================================================
# 🔥 FIREBASE INIT
# =====================================================
cred = credentials.Certificate("firebaseConfig.json")
firebase_admin.initialize_app(cred, {
    "databaseURL": "https://project-b15f6-default-rtdb.asia-southeast1.firebasedatabase.app"
})

alert_ref = db.reference("alerts/scout/person")


DRONE_ROLE = "scout"

print("Loading YOLO...")
model = YOLO("yolov8n.pt")
print("YOLO loaded")

rtsp = "rtsp://127.0.0.1:8554/drone"
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp"

cap = cv2.VideoCapture(rtsp, cv2.CAP_FFMPEG)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 4)

print("RTSP opened:", cap.isOpened())

# Read one frame for warmup
ret, warmup_frame = cap.read()
if ret:
    print("Warming YOLO...")
    model.predict(warmup_frame, verbose=False)
    print("YOLO ready")
else:
    print("Camera warmup failed")

visited = []
last_detect = 0

def get_position(frame_ts):
    data = db.reference(f"drones/{DRONE_ROLE}/telemetry/GLOBAL_POSITION_INT").get()
    if not data:
        return None

    try:
        lat = data["lat"]["value"]
        lon = data["lon"]["value"]
        alt = data["relative_alt"]["value"]
        ts  = data["lat"]["ts"]
    except:
        return None

    if lat is None or lon is None or alt is None:
        return None


    if abs(frame_ts - ts) > 4.0:   # allow network delay
        return None

    return lat, lon, alt


def haversine(lat1, lon1, lat2, lon2):
    R = 6371000
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlambda/2)**2
    return 2 * R * math.atan2(math.sqrt(a), math.sqrt(1-a))


def get_attitude(frame_ts):
    data = db.reference(f"drones/{DRONE_ROLE}/telemetry/AHRS2").get()
    if not data:
        return None

    try:
        yaw = data["yaw"]["value"]
        pitch = data["pitch"]["value"]
        roll = data["roll"]["value"]
        ts = data["yaw"]["ts"]
    except:
        return None

    if abs(frame_ts - ts) > 4.0:
        return None

    return yaw, pitch, roll



def is_duplicate(lat, lon):
    for v in visited:
        d = haversine(v[0], v[1], lat, lon)
        if d < 8:     # 8 meters
            return True
    return False


# ===== YOUR SAME estimate_person_gps FUNCTION =====
def estimate_person_gps(lat, lon, alt, yaw, pitch, roll, w, h, px, py):
    HFOV = math.radians(110)
    VFOV = math.radians(70)
    nx = (px - w/2) / (w/2)
    ny = (py - h/2) / (h/2)
    x = math.tan(HFOV/2) * nx
    y = math.tan(VFOV/2) * ny
    z = 1
    cam_tilt = math.radians(-45)
    y2 = y*math.cos(cam_tilt) - z*math.sin(cam_tilt)
    z2 = y*math.sin(cam_tilt) + z*math.cos(cam_tilt)
    y3 = y2*math.cos(roll) - z2*math.sin(roll)
    z3 = y2*math.sin(roll) + z2*math.cos(roll)
    x4 = x*math.cos(pitch) + z3*math.sin(pitch)
    z4 = -x*math.sin(pitch) + z3*math.cos(pitch)
    y4 = y3
    if z4 <= 0.1:
        return None,None
    scale = alt / z4
    east = x4 * scale
    north = y4 * scale
    n = north*math.cos(yaw) - east*math.sin(yaw)
    e = north*math.sin(yaw) + east*math.cos(yaw)
    new_lat = lat + n / 111320
    new_lon = lon + e / (111320 * math.cos(math.radians(lat)))
    return new_lat, new_lon

# =====================================================
# 🚀 MAIN LOOP
# =====================================================
while True:
    if time.time() - last_detect > 1:
        last_detect = time.time()

        ret, frame = cap.read()
        frame_ts = time.time()

        if not ret:
            continue

        pos = get_position(frame_ts)
        att = get_attitude(frame_ts)

        print("GPS:", pos)
        print("ATT:", att) 
        if not pos or not att:
            continue
        

        lat, lon, alt = pos
        alt = alt / 1000.0
        yaw0, pitch0, roll0 = att

        yaw = math.pi/2 - yaw0
        pitch = -pitch0
        roll = roll0

        results = model(frame, conf=0.6, verbose=False)

        for r in results:
            for box in r.boxes:
                if int(box.cls[0]) != 0:
                    continue

                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)


                p_lat, p_lon = estimate_person_gps(
                    lat, lon, alt,
                    yaw, pitch, roll,
                    frame.shape[1], frame.shape[0],
                    cx, cy
                )

                if p_lat and p_lon and -90 <= p_lat <= 90 and -180 <= p_lon <= 180 and not is_duplicate(p_lat, p_lon):
                    visited.append((p_lat, p_lon))
                    db.reference("targets").push({
                   "lat": p_lat,
                   "lon": p_lon,
                   "status": "pending",
                   "time": datetime.utcnow().isoformat()
                })
                    # 🔔 Trigger buzzer
                    alert_ref.set({
                        "detected": True,
                        "time": time.time()
                    })
                    print("PERSON:", p_lat, p_lon)


        cv2.imshow("Scout", frame)
        cv2.waitKey(1)

    time.sleep(0.02)
