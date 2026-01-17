import time
import math
import firebase_admin
from firebase_admin import credentials, db
from pymavlink import mavutil
from datetime import datetime
import cv2
from ultralytics import YOLO


#  Firebase Initialization
cred = credentials.Certificate("firebaseConfig.json")
firebase_admin.initialize_app(cred, {
    'databaseURL': 'https://project-b15f6-default-rtdb.asia-southeast1.firebasedatabase.app'
})

# Push to Firebase
def push_to_firebase(message_name, index, field, value, unit):
    try:
        ref = db.reference(f"telemetry/{message_name}/{index}")
        ref.set({
            "field": field,
            "value": value,
            "unit": unit,
            "timestamp": datetime.utcnow().isoformat()
        })
    except Exception as e:
        print(f"🔥 Firebase push error: {e}")

#  MAVLink Connection
master = mavutil.mavlink_connection('udp:0.0.0.0:14550')


master.wait_heartbeat(timeout=10)
print("✅ Connected to system:", master.target_system, ", component:", master.target_component)

time.sleep(2)
latest_msgs = {}


# ✅ Define telemetry messages
messages_to_log = {
    "ATTITUDE": {"fields": {"pitch": "rad", "roll": "rad", "yaw": "rad"}, "frequency": 2},
    "VFR_HUD": {"fields": {"alt": "m", "airspeed": "m/s", "groundspeed": "m/s"}, "frequency": 1},
    "GPS_RAW_INT": {"fields": {"lat": "degE7", "lon": "degE7", "alt": "mm", "fix_type": ""}, "frequency": 1},
    "GLOBAL_POSITION_INT": {
        "fields": {"lat": "degE7", "lon": "degE7", "alt": "mm", "relative_alt": "mm", "vx": "cm/s", "vy": "cm/s", "vz": "cm/s"},
        "frequency": 1
    },
    "SYS_STATUS": {"fields": {"voltage_battery": "mV", "current_battery": "cA", "battery_remaining": "%"}, "frequency": 1},
    "HEARTBEAT": {"fields": {"base_mode": "", "system_status": "", "mavlink_version": ""}, "frequency": 1},
    "RC_CHANNELS": {
        "fields": {f"chan{i}_raw": "" for i in range(1, 9)},
        "frequency": 1
    },
    "EKF_STATUS_REPORT": {
        "fields": {"velocity_variance": "", "pos_horiz_variance": "", "pos_vert_variance": "", "flags": ""},
        "frequency": 1
    },
    "RAW_IMU": {
        "fields": {"xacc": "mg", "yacc": "mg", "zacc": "mg", "xgyro": "mrad/s", "ygyro": "mrad/s", "zgyro": "mrad/s"},
        "frequency": 2
    },
    "SCALED_IMU2": {
        "fields": {"xacc": "mg", "yacc": "mg", "zacc": "mg", "xgyro": "mrad/s", "ygyro": "mrad/s", "zgyro": "mrad/s"},
        "frequency": 2
    },
    "POWER_STATUS": {
        "fields": {"Vcc": "mV", "Vservo": "mV", "flags": ""},
        "frequency": 1
    },
    "EXTENDED_SYS_STATE": {
        "fields": {"vtol_state": "", "landed_state": ""},
        "frequency": 1
    },
    "WIND_COV": {
        "fields": {"wind_x": "m/s", "wind_y": "m/s", "wind_z": "m/s", "var_horiz": "", "var_vert": "", "wind_alt": "m"},
        "frequency": 1
    }
}

# ✅ Request telemetry stream
def request_message_interval(master, message_name, frequency_hz):
    try:
        msg_id = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{message_name}")
        interval_us = 1e6 / frequency_hz
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0, msg_id, interval_us, 0, 0, 0, 0, 0
        )
        print(f"📥 Requested {message_name} at {frequency_hz} Hz.")
    except Exception as e:
        print(f"❌ Failed to request {message_name}: {e}")

# ✅ Decode flight mode
def decode_flight_mode(base_mode):
    modes = {
        0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
        5: "LOITER", 6: "RTL", 7: "CIRCLE", 8: "LAND", 9: "DRIFT",
        10: "SPORT", 11: "FLIP", 13: "AVOID_ADSB", 14: "GUIDED_NOGPS"
    }
    return modes.get(base_mode & 0xF, "UNKNOWN")

def set_mode(mode):
    master.set_mode(mode)
    while master.flightmode != mode:
        time.sleep(0.3)

def get_position():
    msg = latest_msgs.get("GLOBAL_POSITION_INT")
    if not msg:
        return None, None, None
    return msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000

def get_yaw():
    msg = latest_msgs.get("ATTITUDE")
    if not msg:
        return 0.0
    return msg.yaw

def get_current_wp():
    msg = latest_msgs.get("MISSION_CURRENT")
    if not msg:
        return 0
    return msg.seq


def goto_location(lat, lon, alt):
    master.mav.set_position_target_global_int_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,
        int(lat * 1e7), int(lon * 1e7), alt,
        0, 0, 0, 0, 0, 0, 0, 0
    )
def drop_package():
    print("[ACTION] Dropping payload")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,
        9,      # SERVO NUMBER
        1900,   # PWM
        0, 0, 0, 0, 0
    )
    time.sleep(2)


def haversine(lat1, lon1, lat2, lon2):
    R = 6371000
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dlat/2)**2 + math.cos(math.radians(lat1)) \
        * math.cos(math.radians(lat2)) * math.sin(dlon/2)**2
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))

def goto_with_timeout(lat, lon, alt, timeout=15, radius=2):
    goto_location(lat, lon, alt)
    start = time.time()
    while time.time() - start < timeout:
        clat, clon, _ = get_position()
        if haversine(clat, clon, lat, lon) < radius:
            return True
    return False

def rtl():
    print("[FAILSAFE] RTL")
    set_mode("RTL")


def estimate_person_gps(lat, lon, alt, yaw, w, h, px, py):
    HFOV = math.radians(69)
    VFOV = math.radians(42)

    x = (px - w / 2) / w
    y = (py - h / 2) / h

    x_m = 2 * alt * math.tan(HFOV / 2) * x
    y_m = 2 * alt * math.tan(VFOV / 2) * y

    north = y_m * math.cos(yaw) - x_m * math.sin(yaw)
    east  = y_m * math.sin(yaw) + x_m * math.cos(yaw)

    return lat + north / 111320, lon + east / (111320 * math.cos(math.radians(lat)))


# ✅ Handle and log message
def log_message(master, message_name, fields_dict, index_dict, file_handle):
    try:
        msg = latest_msgs.get(message_name)

        if msg:
            data = msg.to_dict()
            msg_index = index_dict.get(message_name, 0)
            timestamp = datetime.utcnow().isoformat()

            for key, unit in fields_dict.items():
                if key in data:
                    value = data[key]
                    if message_name == "ATTITUDE" and key in ("pitch", "roll", "yaw"):
                        value = round(math.degrees(value), 3)
                        unit = "deg"
                    row = f"{timestamp},{message_name},{msg_index},{key},{value},{unit}"
                    file_handle.write(row + "\n")
                    push_to_firebase(message_name, msg_index, key, value, unit)
                    print(row)

            if message_name == "HEARTBEAT" and "base_mode" in data:
                mode = decode_flight_mode(data["base_mode"])
                row = f"{timestamp},FLIGHT_MODE,{msg_index},mode,{mode},"
                file_handle.write(row + "\n")
                push_to_firebase("FLIGHT_MODE", msg_index, "mode", mode, "")
                print(row)

            index_dict[message_name] = msg_index + 1
    except Exception as e:
        print(f"⚠️ Error logging {message_name}: {e}")

def update_latest_messages():
    msg = master.recv_match(blocking=False)
    if msg:
        latest_msgs[msg.get_type()] = msg


# ✅ Initialize logger
log_file = "telemetry_log.csv"
with open(log_file, 'w') as f:
    f.write("timestamp,message_name,message_index,field,value,unit\n")

for msg_name, config in messages_to_log.items():
    request_message_interval(master, msg_name, config["frequency"])

print("📡 Logging started... Press Ctrl+C to stop.")
index_map = {}

model = YOLO("yolov8n.pt")
cap = cv2.VideoCapture(0)
visited_people = []
last_detect = 0
try:
    with open(log_file, 'a') as f:
        while True:

            # 🔄 Update MAVLink cache
            update_latest_messages()

            # ===============================
            # 📡 TELEMETRY LOGGING (UNCHANGED)
            # ===============================
            for msg_name, config in messages_to_log.items():
                log_message(master, msg_name, config["fields"], index_map, f)

            # ===============================
            # 👁️ PERSON DETECTION (1 Hz)
            # ===============================
            if time.time() - last_detect > 1.0:
                last_detect = time.time()

                ret, frame = cap.read()
                if ret:
                    results = model(frame, conf=0.6, verbose=False)

                    for r in results:
                        for box in r.boxes:
                            if int(box.cls[0]) != 0:
                                continue

                            print("[DETECTED] Person")

                            # Save current mission state
                            cur_lat, cur_lon, cur_alt = get_position()
                            if cur_lat is None:
                                continue

                            yaw = get_yaw()
                            cur_wp = get_current_wp()

                            cx = int((box.xyxy[0][0] + box.xyxy[0][2]) / 2)
                            cy = int((box.xyxy[0][1] + box.xyxy[0][3]) / 2)

                            p_lat, p_lon = estimate_person_gps(
                                cur_lat, cur_lon, cur_alt,
                                yaw,
                                frame.shape[1], frame.shape[0],
                                cx, cy
                            )

                            if any(haversine(p_lat, p_lon, v[0], v[1]) < 3 for v in visited_people):
                                continue

                            if master.flightmode != "AUTO":
                                continue

                            visited_people.append((p_lat, p_lon))

                            # 🚨 Interrupt mission
                            set_mode("GUIDED")

                            if not goto_with_timeout(p_lat, p_lon, cur_alt):
                                rtl()
                                break

                            drop_package()

                            if not goto_with_timeout(cur_lat, cur_lon, cur_alt):
                                rtl()
                                break

                            master.mav.mission_set_current_send(
                                master.target_system,
                                master.target_component,
                                cur_wp
                            )

                            set_mode("AUTO")
                            print("[RESUMED] Mission continued")

                    cv2.imshow("Drone Camera", frame)
                    cv2.waitKey(1)

            # 💤 Small sleep to avoid CPU overload
            time.sleep(0.01)

except KeyboardInterrupt:
    print("🛑 Logging stopped.")
