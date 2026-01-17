import time
import math
import firebase_admin
from firebase_admin import credentials, db
from pymavlink import mavutil
from datetime import datetime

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
    except Exception as e:
        print(f"⚠️ Error logging {message_name}: {e}")

# ✅ Initialize logger
log_file = "telemetry_log.csv"
with open(log_file, 'w') as f:
    f.write("timestamp,message_name,message_index,field,value,unit\n")

for msg_name, config in messages_to_log.items():
    request_message_interval(master, msg_name, config["frequency"])

print("📡 Logging started... Press Ctrl+C to stop.")
index_map = {}

try:
    with open(log_file, 'a') as f:
        while True:
            for msg_name, config in messages_to_log.items():
                log_message(master, msg_name, config["fields"], index_map, f)
            time.sleep(0.01)
except KeyboardInterrupt:
    print("🛑 Logging stopped.")


#second working one

# import time
# import math
# import firebase_admin
# from firebase_admin import credentials, db
# from pymavlink import mavutil
# from datetime import datetime

# # ---------------- Firebase Initialization ----------------
# cred = credentials.Certificate("firebaseConfig.json")
# firebase_admin.initialize_app(cred, {
#     'databaseURL': 'https://project-b15f6-default-rtdb.asia-southeast1.firebasedatabase.app'
# })

# # ---------------- Push to Firebase ----------------
# def push_to_firebase(message_name, index, field, value, unit):
#     try:
#         ref = db.reference(f"telemetry/{message_name}/{index}")
#         ref.set({
#             "field": field,
#             "value": value,
#             "unit": unit,
#             "timestamp": datetime.utcnow().isoformat()
#         })
#     except Exception as e:
#         print(f"🔥 Firebase push error: {e}")

# # ---------------- MAVLink Connection ----------------
# master = mavutil.mavlink_connection('udp:0.0.0.0:14550')
# master.wait_heartbeat(timeout=10)
# print("✅ Connected to system:", master.target_system, ", component:", master.target_component)
# time.sleep(2)

# # ---------------- Helper for Logging ----------------
# def log_metric(msg_name, index, field, value, unit):
#     row = f"{datetime.utcnow().isoformat()},{msg_name},{index},{field},{value},{unit}"
#     with open("telemetry_log.csv", "a") as f:
#         f.write(row + "\n")
#     push_to_firebase(msg_name, index, field, value, unit)
#     print(row)

# # ---------------- Handlers ----------------
# def handle_attitude(msg, idx):
#     log_metric("ATTITUDE", idx, "pitch", round(math.degrees(msg.pitch), 3), "deg")
#     log_metric("ATTITUDE", idx, "roll", round(math.degrees(msg.roll), 3), "deg")
#     log_metric("ATTITUDE", idx, "yaw", round(math.degrees(msg.yaw), 3), "deg")

# def handle_vfr_hud(msg, idx):
#     log_metric("VFR_HUD", idx, "alt", msg.alt, "m")
#     log_metric("VFR_HUD", idx, "airspeed", msg.airspeed, "m/s")
#     log_metric("VFR_HUD", idx, "groundspeed", msg.groundspeed, "m/s")

# def handle_gps_raw_int(msg, idx):
#     log_metric("GPS_RAW_INT", idx, "lat", msg.lat / 1e7, "deg")
#     log_metric("GPS_RAW_INT", idx, "lon", msg.lon / 1e7, "deg")
#     log_metric("GPS_RAW_INT", idx, "alt", msg.alt / 1000.0, "m")
#     log_metric("GPS_RAW_INT", idx, "fix_type", msg.fix_type, "")
#     log_metric("GPS_RAW_INT", idx, "satellites_visible", msg.satellites_visible, "")

# def handle_global_position_int(msg, idx):
#     log_metric("GLOBAL_POSITION_INT", idx, "lat", msg.lat / 1e7, "deg")
#     log_metric("GLOBAL_POSITION_INT", idx, "lon", msg.lon / 1e7, "deg")
#     log_metric("GLOBAL_POSITION_INT", idx, "alt", msg.alt / 1000.0, "m")
#     log_metric("GLOBAL_POSITION_INT", idx, "relative_alt", msg.relative_alt / 1000.0, "m")
#     log_metric("GLOBAL_POSITION_INT", idx, "vx", msg.vx / 100.0, "m/s")
#     log_metric("GLOBAL_POSITION_INT", idx, "vy", msg.vy / 100.0, "m/s")
#     log_metric("GLOBAL_POSITION_INT", idx, "vz", msg.vz / 100.0, "m/s")

# def handle_sys_status(msg, idx):
#     log_metric("SYS_STATUS", idx, "voltage_battery", msg.voltage_battery / 1000.0, "V")
#     log_metric("SYS_STATUS", idx, "current_battery", msg.current_battery / 100.0, "A")
#     log_metric("SYS_STATUS", idx, "battery_remaining", msg.battery_remaining, "%")

# def handle_heartbeat(msg, idx):
#     log_metric("HEARTBEAT", idx, "base_mode", msg.base_mode, "")
#     log_metric("HEARTBEAT", idx, "system_status", msg.system_status, "")
#     log_metric("HEARTBEAT", idx, "mavlink_version", msg.mavlink_version, "")

# def handle_rc_channels(msg, idx):
#     for i in range(1, 9):
#         val = getattr(msg, f"chan{i}_raw")
#         log_metric("RC_CHANNELS", idx, f"chan{i}_raw", val, "us")

# def handle_ekf_status(msg, idx):
#     log_metric("EKF_STATUS_REPORT", idx, "velocity_variance", msg.velocity_variance, "")
#     log_metric("EKF_STATUS_REPORT", idx, "pos_horiz_variance", msg.pos_horiz_variance, "")
#     log_metric("EKF_STATUS_REPORT", idx, "pos_vert_variance", msg.pos_vert_variance, "")
#     log_metric("EKF_STATUS_REPORT", idx, "flags", msg.flags, "")

# def handle_raw_imu(msg, idx):
#     log_metric("RAW_IMU", idx, "xacc", msg.xacc, "mg")
#     log_metric("RAW_IMU", idx, "yacc", msg.yacc, "mg")
#     log_metric("RAW_IMU", idx, "zacc", msg.zacc, "mg")
#     log_metric("RAW_IMU", idx, "xgyro", msg.xgyro, "mrad/s")
#     log_metric("RAW_IMU", idx, "ygyro", msg.ygyro, "mrad/s")
#     log_metric("RAW_IMU", idx, "zgyro", msg.zgyro, "mrad/s")

# def handle_scaled_imu2(msg, idx):
#     log_metric("SCALED_IMU2", idx, "xacc", msg.xacc, "mg")
#     log_metric("SCALED_IMU2", idx, "yacc", msg.yacc, "mg")
#     log_metric("SCALED_IMU2", idx, "zacc", msg.zacc, "mg")
#     log_metric("SCALED_IMU2", idx, "xgyro", msg.xgyro, "mrad/s")
#     log_metric("SCALED_IMU2", idx, "ygyro", msg.ygyro, "mrad/s")
#     log_metric("SCALED_IMU2", idx, "zgyro", msg.zgyro, "mrad/s")

# def handle_power_status(msg, idx):
#     log_metric("POWER_STATUS", idx, "Vcc", msg.Vcc, "mV")
#     log_metric("POWER_STATUS", idx, "Vservo", msg.Vservo, "mV")
#     log_metric("POWER_STATUS", idx, "flags", msg.flags, "")

# def handle_extended_sys(msg, idx):
#     log_metric("EXTENDED_SYS_STATE", idx, "vtol_state", msg.vtol_state, "")
#     log_metric("EXTENDED_SYS_STATE", idx, "landed_state", msg.landed_state, "")

# def handle_wind_cov(msg, idx):
#     log_metric("WIND_COV", idx, "wind_x", msg.wind_x, "m/s")
#     log_metric("WIND_COV", idx, "wind_y", msg.wind_y, "m/s")
#     log_metric("WIND_COV", idx, "wind_z", msg.wind_z, "m/s")
#     log_metric("WIND_COV", idx, "var_horiz", msg.var_horiz, "")
#     log_metric("WIND_COV", idx, "var_vert", msg.var_vert, "")
#     log_metric("WIND_COV", idx, "wind_alt", msg.wind_alt, "m")

# # ---------------- Message Handlers Map ----------------
# handlers = {
#     "ATTITUDE": handle_attitude,
#     "VFR_HUD": handle_vfr_hud,
#     "GPS_RAW_INT": handle_gps_raw_int,
#     "GLOBAL_POSITION_INT": handle_global_position_int,
#     "SYS_STATUS": handle_sys_status,
#     "HEARTBEAT": handle_heartbeat,
#     "RC_CHANNELS": handle_rc_channels,
#     "EKF_STATUS_REPORT": handle_ekf_status,
#     "RAW_IMU": handle_raw_imu,
#     "SCALED_IMU2": handle_scaled_imu2,
#     "POWER_STATUS": handle_power_status,
#     "EXTENDED_SYS_STATE": handle_extended_sys,
#     "WIND_COV": handle_wind_cov,
# }

# # ---------------- CSV Header ----------------
# with open("telemetry_log.csv", "w") as f:
#     f.write("timestamp,message_name,message_index,field,value,unit\n")

# # ---------------- Main Loop ----------------
# print("📡 Logging started... Press Ctrl+C to stop.")
# counters = {}

# try:
#     while True:
#         msg = master.recv_match(blocking=True, timeout=1)
#         if msg:
#             name = msg.get_type()
#             if name in handlers:
#                 idx = counters.get(name, 0)
#                 handlers[name](msg, idx)
#                 counters[name] = idx + 1
# except KeyboardInterrupt:
#     print("🛑 Logging stopped.")

#all data


# import time
# import math
# import firebase_admin
# from firebase_admin import credentials, db
# from pymavlink import mavutil
# from datetime import datetime

# # ---------------- Firebase Initialization ----------------
# cred = credentials.Certificate("firebaseConfig.json")
# firebase_admin.initialize_app(cred, {
#     'databaseURL': 'https://project-b15f6-default-rtdb.asia-southeast1.firebasedatabase.app'
# })

# # ---------------- Push to Firebase ----------------
# def push_to_firebase(message_name, index, field, value, unit):
#     try:
#         ref = db.reference(f"telemetry/{message_name}/{index}/{field}")
#         ref.set({
#             "value": value,
#             "unit": unit,
#             "timestamp": datetime.utcnow().isoformat()
#         })
#     except Exception as e:
#         print(f"🔥 Firebase push error: {e}")

# # ---------------- MAVLink Connection ----------------
# master = mavutil.mavlink_connection('udp:0.0.0.0:14550')
# print("⏳ Waiting for heartbeat...")
# master.wait_heartbeat(timeout=10)
# print(f"✅ Connected to system {master.target_system}, component {master.target_component}")
# time.sleep(2)

# # ---------------- Telemetry Messages Configuration ----------------
# messages_to_log = {
#     "ATTITUDE": {"fields": {"pitch": "rad", "roll": "rad", "yaw": "rad"}, "frequency": 2},
#     "VFR_HUD": {"fields": {"alt": "m", "airspeed": "m/s", "groundspeed": "m/s"}, "frequency": 1},
#     "GPS_RAW_INT": {"fields": {"lat": "degE7", "lon": "degE7", "alt": "mm", "fix_type": ""}, "frequency": 1},
#     "GLOBAL_POSITION_INT": {
#         "fields": {"lat": "degE7", "lon": "degE7", "alt": "mm", "relative_alt": "mm", "vx": "cm/s", "vy": "cm/s", "vz": "cm/s"},
#         "frequency": 1
#     },
#     "SYS_STATUS": {"fields": {"voltage_battery": "mV", "current_battery": "cA", "battery_remaining": "%"}, "frequency": 1},
#     "HEARTBEAT": {"fields": {"base_mode": "", "system_status": "", "mavlink_version": ""}, "frequency": 1},
#     "RC_CHANNELS": {
#         "fields": {f"chan{i}_raw": "" for i in range(1, 9)},
#         "frequency": 1
#     },
#     "EKF_STATUS_REPORT": {
#         "fields": {"velocity_variance": "", "pos_horiz_variance": "", "pos_vert_variance": "", "flags": ""},
#         "frequency": 1
#     },
#     "RAW_IMU": {
#         "fields": {"xacc": "mg", "yacc": "mg", "zacc": "mg", "xgyro": "mrad/s", "ygyro": "mrad/s", "zgyro": "mrad/s"},
#         "frequency": 2
#     },
#     "SCALED_IMU2": {
#         "fields": {"xacc": "mg", "yacc": "mg", "zacc": "mg", "xgyro": "mrad/s", "ygyro": "mrad/s", "zgyro": "mrad/s"},
#         "frequency": 2
#     },
#     "POWER_STATUS": {
#         "fields": {"Vcc": "mV", "Vservo": "mV", "flags": ""},
#         "frequency": 1
#     },
#     "EXTENDED_SYS_STATE": {
#         "fields": {"vtol_state": "", "landed_state": ""},
#         "frequency": 1
#     },
#     "WIND_COV": {
#         "fields": {"wind_x": "m/s", "wind_y": "m/s", "wind_z": "m/s", "var_horiz": "", "var_vert": "", "wind_alt": "m"},
#         "frequency": 1
#     }
# }

# # ---------------- Request Message Interval ----------------
# def request_message_interval(master, message_name, frequency_hz):
#     try:
#         msg_id = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{message_name}")
#         interval_us = int(1e6 / frequency_hz)
#         master.mav.command_long_send(
#             master.target_system,
#             master.target_component,
#             mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
#             0,
#             msg_id,
#             interval_us,
#             0, 0, 0, 0, 0
#         )
#         print(f"📥 Requested {message_name} at {frequency_hz} Hz.")
#     except Exception as e:
#         print(f"❌ Failed to request {message_name}: {e}")

# # ---------------- Decode Flight Mode ----------------
# def decode_flight_mode(base_mode):
#     modes = {
#         0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
#         5: "LOITER", 6: "RTL", 7: "CIRCLE", 8: "LAND", 9: "DRIFT",
#         10: "SPORT", 11: "FLIP", 13: "AVOID_ADSB", 14: "GUIDED_NOGPS"
#     }
#     return modes.get(base_mode & 0xF, "UNKNOWN")

# # ---------------- Log Each Message ----------------
# def log_message(master, message_name, fields_dict, index_dict, file_handle):
#     try:
#         msg = master.recv_match(type=message_name, blocking=False, timeout=0.1)
#         if msg:
#             data = msg.to_dict()
#             msg_index = index_dict.get(message_name, 0)
#             timestamp = datetime.utcnow().isoformat()

#             for key, unit in fields_dict.items():
#                 if key in data:
#                     value = data[key]
#                     # Convert radians to degrees for ATTITUDE fields
#                     if message_name == "ATTITUDE" and key in ("pitch", "roll", "yaw"):
#                         value = round(math.degrees(value), 3)
#                         unit = "deg"
#                     row = f"{timestamp},{message_name},{msg_index},{key},{value},{unit}"
#                     file_handle.write(row + "\n")
#                     push_to_firebase(message_name, msg_index, key, value, unit)
#                     print(row)

#             # Special handling for flight mode from HEARTBEAT
#             if message_name == "HEARTBEAT" and "base_mode" in data:
#                 mode = decode_flight_mode(data["base_mode"])
#                 row = f"{timestamp},FLIGHT_MODE,{msg_index},mode,{mode},"
#                 file_handle.write(row + "\n")
#                 push_to_firebase("FLIGHT_MODE", msg_index, "mode", mode, "")
#                 print(row)

#             index_dict[message_name] = msg_index + 1
#     except Exception as e:
#         print(f"⚠️ Error logging {message_name}: {e}")

# # ---------------- Initialize Logging ----------------
# log_file = "telemetry_log.csv"
# with open(log_file, 'w') as f:
#     f.write("timestamp,message_name,message_index,field,value,unit\n")

# # Request all configured messages
# for msg_name, config in messages_to_log.items():
#     request_message_interval(master, msg_name, config["frequency"])

# print("📡 Logging started... Press Ctrl+C to stop.")
# index_map = {}

# try:
#     with open(log_file, 'a') as f:
#         while True:
#             for msg_name, config in messages_to_log.items():
#                 log_message(master, msg_name, config["fields"], index_map, f)
#             time.sleep(0.01)
# except KeyboardInterrupt:
#     print("🛑 Logging stopped.")





