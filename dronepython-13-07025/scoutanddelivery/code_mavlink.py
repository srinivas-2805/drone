import time
import math
import firebase_admin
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

alert_ref = db.reference("alerts/scout/person")
last_buzz = 0


DRONE_ROLE = "scout"

# =====================================================
# 🚁 CONNECT TO DRONE
# =====================================================
print("Connecting to Scout Drone...")
master = mavutil.mavlink_connection("udp:0.0.0.0:14550")
master.wait_heartbeat()
print("Scout Drone Connected")
print("System:", master.target_system, "Component:", master.target_component)
print("Requesting telemetry streams...")
master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    10,
    1
)





# =====================================================
# 🧠 MAVLink MESSAGE CACHE
# =====================================================
latest_msgs = {}

messages_to_log = {
    "AHRS2": {"fields": ["pitch","roll","yaw"], "freq": 10},
    "GLOBAL_POSITION_INT": {"fields": ["lat","lon","relative_alt"], "freq": 5},
    "SYS_STATUS": {"fields": ["voltage_battery","battery_remaining"], "freq": 1},
    "HEARTBEAT": {"fields": ["base_mode"], "freq": 1}
}

telemetry_buffer = {}

def update_msgs():
    while True:
        msg = master.recv_match(blocking=False)
        if msg is None:
            break

        mtype = msg.get_type()
        if mtype in messages_to_log:
            latest_msgs[mtype] = msg
            print("MAVLink:", mtype)

        print("MAVLink:", msg.get_type())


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

# for m in messages_to_log:
#     request_message(m, messages_to_log[m]["freq"])

def push_telemetry(msg, idx, field, value):
    telemetry_buffer[f"{msg}_{field}"] = {
        "value": value,
        "time": datetime.utcnow().isoformat(),
        "ts": time.time()     # Unix timestamp for synchronization
    }


def log_telemetry():
    for msg_name in messages_to_log:
        msg = latest_msgs.get(msg_name)
        if not msg:
            continue

        data = msg.to_dict()

        for f in messages_to_log[msg_name]["fields"]:
            if f in data:
                val = data[f]
                if msg_name=="AHRS2":
                    val = round(val, 6)   # keep radians

                if msg_name=="GLOBAL_POSITION_INT" and f in ["lat","lon"]:
                    val = val/1e7
                if msg_name=="GLOBAL_POSITION_INT" and f=="relative_alt":
                    val = val/1000

                push_telemetry(msg_name, 0, f, val)
                print("Telemetry updated:", telemetry_buffer)



def set_rc(channel, pwm):
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,
        channel,   # servo / RC channel number
        pwm,       # PWM value
        0,0,0,0,0
    )

def buzz_alert():
    print("🚨 Person detected – buzzer ON")
    set_rc(7, 1250)     # turn buzzer ON
    time.sleep(0.7)
    set_rc(7, 1500)     # turn OFF


# =====================================================
# 🚀 MAIN LOOP
# =====================================================
while True:
    update_msgs()
    log_telemetry()
    # 🔔 Check person detection alert
    alert = alert_ref.get()
    if alert and alert.get("detected"):
        now = time.time()
        if now - last_buzz > 3:   # prevent continuous buzzing
            buzz_alert()
            last_buzz = now

            # reset alert so it doesn't repeat
            alert_ref.set({"detected": False})

    if telemetry_buffer:
        db.reference(f"drones/{DRONE_ROLE}/telemetry").update(telemetry_buffer)
        telemetry_buffer.clear()

    time.sleep(0.1)
