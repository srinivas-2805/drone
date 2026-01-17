import time
import math
import firebase_admin
from firebase_admin import credentials, db
from pymavlink import mavutil
from datetime import datetime

# ✅ Firebase Initialization
cred = credentials.Certificate("firebaseConfig.json")
firebase_admin.initialize_app(cred, {
    'databaseURL': 'https://project-b15f6-default-rtdb.asia-southeast1.firebasedatabase.app'
})

# ✅ Push to Firebase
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

# ✅ MAVLink Connection (via USB)
# master = mavutil.mavlink_connection('/dev/ttyACM0', baud=57600)
master = mavutil.mavlink_connection('/dev/ttyUSB0', baud=57600)

master.wait_heartbeat(timeout=10)
print("✅ Connected to system:", master.target_system, ", component:", master.target_component)

time.sleep(2)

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

# ✅ Handle and log message
def log_message(master, message_name, fields_dict, index_dict, file_handle):
    try:
        msg = master.recv_match(type=message_name, blocking=False, timeout=0.1)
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
            return True
    except Exception as e:
        print(f"⚠️ Error logging {message_name}: {e}")
    return False

# ✅ Initialize log file
log_file = "telemetry_log.csv"
with open(log_file, 'w') as f:
    f.write("timestamp,message_name,message_index,field,value,unit\n")

# ✅ Request all messages
for msg_name, config in messages_to_log.items():
    request_message_interval(master, msg_name, config["frequency"])

print("📡 Logging started... Press Ctrl+C to stop.")
index_map = {}
last_msg_time = time.time()
timeout_seconds = 10  # Seconds of no messages before declaring disconnect

# ✅ Start logging loop
try:
    with open(log_file, 'a') as f:
        while True:
            message_received = False
            for msg_name, config in messages_to_log.items():
                received = log_message(master, msg_name, config["fields"], index_map, f)
                if received:
                    message_received = True

            if message_received:
                last_msg_time = time.time()
            elif time.time() - last_msg_time > timeout_seconds:
                print("❌ Connection lost. Cleaning up telemetry data...")
                try:
                    db.reference("telemetry").delete()
                    print("🧹 Firebase telemetry data deleted.")
                except Exception as e:
                    print(f"🔥 Error deleting Firebase data: {e}")
                break  # stop logging
            time.sleep(0.01)
except KeyboardInterrupt:
    print("🛑 Logging stopped by user.")
