import time
import math
import cv2
import firebase_admin
from firebase_admin import credentials, db
from pymavlink import mavutil
from ultralytics import YOLO
from datetime import datetime



# =====================================================
# 🔥 FIREBASE INIT
# =====================================================
cred = credentials.Certificate("firebaseConfig.json")
firebase_admin.initialize_app(cred, {
    "databaseURL": "https://project-b15f6-default-rtdb.asia-southeast1.firebasedatabase.app"
})


#python3 -m venv venv
#source venv/bin/activate


DRONE_ROLE = "scout"

# =====================================================
# 🚁 CONNECT TO DRONE
# =====================================================
print("Connecting to Scout Drone...")
master = mavutil.mavlink_connection("udp:0.0.0.0:14550")
#master = mavutil.mavlink_connection("udp:10.0.0.5:14550") # for wifi usb dongle




#master = mavutil.mavlink_connection("udp:10.0.0.3:14550")


master.wait_heartbeat()
print("Scout Drone Connected")

master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_POSITION,
    5,
    1
)


# =====================================================
# 🧠 MAVLink MESSAGE CACHE
# =====================================================
latest_msgs = {}

messages_to_log = {
    "ATTITUDE": {"fields": ["pitch","roll","yaw"], "freq": 5},
    "GLOBAL_POSITION_INT": {"fields": ["lat","lon","relative_alt"], "freq": 5},
    "SYS_STATUS": {"fields": ["voltage_battery","battery_remaining"], "freq": 1},
    "HEARTBEAT": {"fields": ["base_mode"], "freq": 1}
}


def update_msgs():
    while True:
        msg = master.recv_match(type=list(messages_to_log.keys()), blocking=False)
        if msg is None:
            break
        latest_msgs[msg.get_type()] = msg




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
# 🔥 FIREBASE TELEMETRY PUSH
# =====================================================
# def push_telemetry(msg, idx, field, value):
#     db.reference(f"drones/{DRONE_ROLE}/telemetry/{msg}/{idx}/{field}").set({
#         "value": value,
#         "time": datetime.utcnow().isoformat()
#     })

last_push = {}

telemetry_buffer = {}




def push_telemetry(msg, idx, field, value):
    telemetry_buffer[f"{msg}/{field}"] = {
        "value": value,
        "time": datetime.utcnow().isoformat()
    }



# =====================================================
# 📡 TELEMETRY LOGGER
# =====================================================


def log_telemetry():
    for msg_name in messages_to_log:
        msg = latest_msgs.get(msg_name)
        if not msg:
            continue

        data = msg.to_dict()

        for f in messages_to_log[msg_name]["fields"]:
            if f in data:
                val = data[f]
                if msg_name=="ATTITUDE":
                    val = round(math.degrees(val),3)
                if msg_name=="GLOBAL_POSITION_INT" and f in ["lat","lon"]:
                    val = val/1e7
                if msg_name=="GLOBAL_POSITION_INT" and f=="relative_alt":
                    val = val/1000

                push_telemetry(msg_name, 0, f, val)


# =====================================================
# 🛰️ POSITION + YAW
# =====================================================
def get_position():
    msg = latest_msgs.get("GLOBAL_POSITION_INT")
    if not msg:
        return None,None,None
    return msg.lat/1e7, msg.lon/1e7, msg.relative_alt/1000

# def get_yaw():
#     msg = latest_msgs.get("ATTITUDE")
#     return msg.yaw if msg else 0

def get_yaw_rad():
    msg = latest_msgs.get("ATTITUDE")
    return msg.yaw if msg else 0

def get_yaw_deg():
    msg = latest_msgs.get("ATTITUDE")
    return math.degrees(msg.yaw) if msg else 0

def is_duplicate(lat, lon):
    for v in visited:
        d = mavutil.distance_two(v[0], v[1], lat, lon)
        if d < 8:   # 8 meters
            return True
    return False




# =====================================================
# 🎯 PERSON GPS
# =====================================================
def estimate_person_gps(lat, lon, alt, yaw, pitch, roll, w, h, px, py):
    print("🧭 Drone:", lat, lon, "Alt:", alt, "Yaw:", yaw, "Pitch:", pitch)

    HFOV = math.radians(110)
    VFOV = math.radians(70)

    # normalize pixel
    nx = (px - w/2) / (w/2)
    ny = (py - h/2) / (h/2)

    # ray in camera frame
    x = math.tan(HFOV/2) * nx
    y = math.tan(VFOV/2) * ny
    z = 1

    # rotate for camera tilt (45° downward)
    cam_tilt = math.radians(-45)
    y2 = y*math.cos(cam_tilt) - z*math.sin(cam_tilt)
    z2 = y*math.sin(cam_tilt) + z*math.cos(cam_tilt)
    x2 = x

    # rotate for drone roll
    y3 = y2*math.cos(roll) - z2*math.sin(roll)
    z3 = y2*math.sin(roll) + z2*math.cos(roll)
    x3 = x2

    # rotate for drone pitch
    x4 = x3*math.cos(pitch) + z3*math.sin(pitch)
    z4 = -x3*math.sin(pitch) + z3*math.cos(pitch)
    y4 = y3

    # scale to ground
    if z4 <= 0.1:
        return None, None
    scale = alt / z4

    east  = x4 * scale
    north = y4 * scale

    # rotate by yaw
    n = north*math.cos(yaw) - east*math.sin(yaw)
    e = north*math.sin(yaw) + east*math.cos(yaw)

    new_lat = lat + n / 111320
    new_lon = lon + e / (111320 * math.cos(math.radians(lat)))

    return new_lat, new_lon


# =====================================================
# 👁️ YOLO + HDMI
# =====================================================

#model = YOLO("yolov8n_openvino_model") for intel

model = YOLO("yolov8n.pt")

# cap = cv2.VideoCapture(2)
cap = cv2.VideoCapture("rtsp://127.0.0.1:8554/drone", cv2.CAP_FFMPEG)
#cap = cv2.VideoCapture("rtsp://127.0.0.1:8554/drone?tcp",cv2.CAP_FFMPEG)






#cap = cv2.VideoCapture(1, cv2.CAP_V4L2)   # HDMI capture for forcing linux video driver if video is slow and black
visited = []
last_detect = 0

# ======================================
# 🔊 AUDIO TRIGGER SERVO
# ======================================
AUDIO_SERVO = 9      # Change if your servo is on another output
AUDIO_ON = 1600
AUDIO_OFF = 1500

def trigger_audio():
    print("🔊 Playing detection audio...")

    # Press audio button
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,
        AUDIO_SERVO,
        AUDIO_ON,
        0, 0, 0, 0, 0
    )

    time.sleep(5)

    # Release audio button
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,
        AUDIO_SERVO,
        AUDIO_OFF,
        0, 0, 0, 0, 0
    )


# =====================================================
# 🚀 MAIN LOOP
# =====================================================
# =====================================================
# 🚀 MAIN LOOP
# =====================================================
while True:
    update_msgs()
    log_telemetry()

    if telemetry_buffer:
        db.reference(f"drones/{DRONE_ROLE}/telemetry").update(telemetry_buffer)
        telemetry_buffer.clear()

    # Safety: wait until MAVLink is alive
    if "HEARTBEAT" not in latest_msgs:
        time.sleep(0.1)
        continue

    # Run detection once per second
    if time.time() - last_detect > 1:
        last_detect = time.time()

        ret, frame = cap.read()
        if not ret:
            continue

        results = model(frame, conf=0.6, verbose=False)

        for r in results:
            for box in r.boxes:

                # Only person class
                if int(box.cls[0]) != 0:
                    continue

                lat, lon, alt = get_position()
                if lat is None:
                    continue

                # Pixel center of detection
                cx = int((box.xyxy[0][0] + box.xyxy[0][2]) / 2)
                cy = int((box.xyxy[0][1] + box.xyxy[0][3]) / 2)

                att = latest_msgs.get("ATTITUDE")
                if not att:
                    continue

                # Convert ArduPilot angles to math frame
                yaw   = math.pi / 2 - att.yaw
                pitch = -att.pitch
                roll  = att.roll

                # Estimate target GPS
                p_lat, p_lon = estimate_person_gps(
                    lat, lon, alt,
                    yaw, pitch, roll,
                    frame.shape[1], frame.shape[0],
                    cx, cy
                )

                if p_lat is None:
                    continue

                # Avoid duplicate detections
                if is_duplicate(p_lat, p_lon):
                    continue

                visited.append((p_lat, p_lon))

                # Push to Firebase
                db.reference("targets").push({
                    "lat": p_lat,
                    "lon": p_lon,
                    "status": "pending",
                    "time": datetime.utcnow().isoformat()
                })

                print("📤 PERSON FOUND:", p_lat, p_lon)
                trigger_audio()

        cv2.imshow("Scout", frame)
        cv2.waitKey(1)

    time.sleep(0.02)
