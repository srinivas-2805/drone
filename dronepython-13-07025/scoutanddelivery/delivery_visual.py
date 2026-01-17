import time
import math
import firebase_admin
import cv2
from ultralytics import YOLO
from firebase_admin import credentials, db
from pymavlink import mavutil
from datetime import datetime

# =====================================================
# 🔥 FIREBASE INIT
# =====================================================
cred = credentials.Certificate("firebaseConfig.json")
firebase_admin.initialize_app(cred, {
    "databaseURL": "https://project-b15f6-default-rtdb.asia-southeast1.firebasedatabase.app"
})

model = YOLO("yolov8n.pt")
cap = cv2.VideoCapture(0)   # HDMI capture device (change if needed)


targets_ref = db.reference("targets")

CRUISE_ALT = 20    # fly height
DROP_ALT   = 3     # drop height
SAFE_ALT   = 10    # after drop


# =====================================================
# 🚁 CONNECT TO DELIVERY DRONE
# =====================================================
print("Connecting to Delivery Drone...")
master = mavutil.mavlink_connection("udp:0.0.0.0:14551")
#master = mavutil.mavlink_connection('/dev/ttyACM0', baud=115200)


master.wait_heartbeat()
print("Delivery Drone Connected")

# =====================================================
# 📡 TELEMETRY DEFINITIONS
# =====================================================
messages_to_log = {
    "ATTITUDE": {"fields": {"pitch":"rad","roll":"rad","yaw":"rad"}, "freq": 2},
    "GLOBAL_POSITION_INT": {"fields": {"lat":"degE7","lon":"degE7","relative_alt":"mm"}, "freq": 2},
    "SYS_STATUS": {"fields": {"voltage_battery":"mV","battery_remaining":"%"}, "freq": 1},
    "HEARTBEAT": {"fields": {"base_mode":""}, "freq": 1}
}

def request_message(msg, hz):
    try:
        msg_id = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{msg}")
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0, msg_id, int(1e6/hz), 0,0,0,0,0
        )
    except:
        pass

for m in messages_to_log:
    request_message(m, messages_to_log[m]["freq"])

# =====================================================
# 🧠 MAVLink Cache
# =====================================================
latest = {}

def update_msgs():
    while True:
        msg = master.recv_match(blocking=False)
        if not msg:
            break
        latest[msg.get_type()] = msg

# =====================================================
# 🔥 Firebase Telemetry
# =====================================================
last_push = {}

def push_telemetry(msg, idx, field, value):
    now = time.time()
    key = f"{msg}_{field}"
    if now - last_push.get(key, 0) < 1:
        return
    last_push[key] = now

    db.reference(f"drones/delivery/telemetry/{msg}/{field}").set({
        "value": value,
        "time": datetime.utcnow().isoformat()
    })



def log_telemetry():
    for msg_name in messages_to_log:
        msg = latest.get(msg_name)
        if not msg:
            continue

        data = msg.to_dict()

        for f in messages_to_log[msg_name]["fields"]:
            if f in data:
                v = data[f]
                if msg_name=="ATTITUDE":
                    v = round(math.degrees(v),3)
                if msg_name=="GLOBAL_POSITION_INT" and f in ["lat","lon"]:
                    v = v/1e7
                if msg_name=="GLOBAL_POSITION_INT" and f=="relative_alt":
                    v = v/1000

                push_telemetry(msg_name, 0, f, v)


# =====================================================
# Flight Control
# =====================================================
def set_mode(mode):
    master.set_mode(mode)
    while master.flightmode != mode:
        time.sleep(0.5)

def get_position():
    msg = latest.get("GLOBAL_POSITION_INT")
    if not msg:
        return None,None,None
    return msg.lat/1e7, msg.lon/1e7, msg.relative_alt/1000

def low_battery():
    msg = latest.get("SYS_STATUS")
    if msg and msg.battery_remaining < 20:
        return True
    return False

def goto(lat, lon, alt):
    master.mav.set_position_target_global_int_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111000111,
        int(lat*1e7), int(lon*1e7), alt,
        0,0,0,0,0,0,0,0
    )

def haversine(a,b,c,d):
    R=6371000
    return 2*R*math.asin(math.sqrt(
        math.sin(math.radians(c-a)/2)**2 +
        math.cos(math.radians(a))*math.cos(math.radians(c))*
        math.sin(math.radians(d-b)/2)**2
    ))

def drop_package():
    print("📦 Dropping payload")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,9,1900,0,0,0,0,0
    )
    time.sleep(2)

def estimate_person_gps(lat, lon, alt, yaw, w, h, px, py):
    HFOV = math.radians(69)
    VFOV = math.radians(42)

    dx = (px - w/2)/w
    dy = (py - h/2)/h

    x = 2 * alt * math.tan(HFOV/2) * dx
    y = 2 * alt * math.tan(VFOV/2) * dy

    north = y*math.cos(yaw) - x*math.sin(yaw)
    east  = y*math.sin(yaw) + x*math.cos(yaw)

    return lat + north/111320, lon + east/(111320*math.cos(math.radians(lat)))

def get_yaw():
    msg = latest.get("ATTITUDE")
    if not msg:
        return 0
    return msg.yaw

def refine_target_with_camera():
    print("👁️ Visual lock on target...")
    for _ in range(10):   # try for 10 frames
        ret, frame = cap.read()
        if not ret:
            continue

        results = model(frame, conf=0.6, verbose=False)

        for r in results:
            for box in r.boxes:
                if int(box.cls[0]) == 0:  # PERSON
                    cx = int((box.xyxy[0][0] + box.xyxy[0][2]) / 2)
                    cy = int((box.xyxy[0][1] + box.xyxy[0][3]) / 2)

                    lat, lon, alt = get_position()
                    yaw = get_yaw()

                    p_lat, p_lon = estimate_person_gps(
                        lat, lon, alt, yaw,
                        frame.shape[1], frame.shape[0],
                        cx, cy
                    )

                    print("🎯 Refined target:", p_lat, p_lon)
                    return p_lat, p_lon

        time.sleep(0.2)

    print("⚠️ Visual lock failed — using scout GPS")
    return None, None


# =====================================================
# Pick Nearest Target
# =====================================================
def get_nearest(targets, clat, clon):
    best=None
    dist=1e9
    for k,t in targets.items():
        if t["status"]=="pending":
            d=haversine(clat,clon,t["lat"],t["lon"])
            if d<dist:
                dist=d
                best=(k,t)
    return best

# =====================================================
# 🚀 MAIN LOOP
# =====================================================
print("🚀 Delivery Drone Active")
set_mode("AUTO")

while True:
    update_msgs()
    log_telemetry()

    if low_battery():
        print("🔋 Low battery → RTL")
        set_mode("RTL")
        break

    clat, clon, alt = get_position()
    if clat is None:
        continue

    targets = targets_ref.get()
    if not targets:
        print("📭 No targets → RTL")
        set_mode("RTL")
        break

    nearest = get_nearest(targets, clat, clon)
    if not nearest:
        print("✅ All delivered → RTL")
        set_mode("RTL")
        break

    key, t = nearest
    lat, lon = t["lat"], t["lon"]
    print("🎯 Delivering to", lat, lon)

    targets_ref.child(key).update({"status": "delivering"})

    # ───────── Fly to scout GPS ─────────
    set_mode("GUIDED")
    goto(lat, lon, CRUISE_ALT)

    while True:
        update_msgs()
        clat, clon, _ = get_position()
        if clat and haversine(clat, clon, lat, lon) < 3:
            break
        time.sleep(0.5)

    # ───────── Visual refinement ─────────
    r_lat, r_lon = refine_target_with_camera()
    if r_lat:
        lat, lon = r_lat, r_lon
        goto(lat, lon, CRUISE_ALT)

        while True:
            update_msgs()
            clat, clon, _ = get_position()
            if clat and haversine(clat, clon, lat, lon) < 1:
                break
            time.sleep(0.3)

    # ───────── Descend ─────────
    print("⬇️ Descending to drop height")
    goto(lat, lon, DROP_ALT)

    while True:
        update_msgs()
        _, _, h = get_position()
        if h is not None and h < DROP_ALT + 0.5:
            break
        time.sleep(0.3)

    # ───────── Drop ─────────
    drop_package()

    # ───────── Climb ─────────
    print("⬆️ Climbing to safe height")
    goto(lat, lon, SAFE_ALT)

    while True:
        update_msgs()
        _, _, h = get_position()
        if h is not None and h > SAFE_ALT - 0.5:
            break
        time.sleep(0.3)

    # ───────── Mark delivered ─────────
    targets_ref.child(key).update({
        "status": "delivered",
        "time": datetime.utcnow().isoformat()
    })

    print("✅ Delivered — finding next target")
    time.sleep(2)
