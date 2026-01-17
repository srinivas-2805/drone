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

targets_ref = db.reference("targets")

CRUISE_ALT = 20
DROP_ALT   = 3
SAFE_ALT   = 10

MAX_PACKETS = 5
delivered_count = 0


# =====================================================
# 🚁 CONNECT TO DELIVERY DRONE
# =====================================================
print("Connecting to Delivery Drone...")
master = mavutil.mavlink_connection("udp:0.0.0.0:14552")
master.wait_heartbeat()
print("Delivery Drone Connected")
master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_POSITION,
    5,
    1
)


# =====================================================
# 📡 TELEMETRY SETUP
# =====================================================
messages_to_log = {
    "ATTITUDE": {"freq": 2},
    "GLOBAL_POSITION_INT": {"freq": 2},
    "SYS_STATUS": {"freq": 1}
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

def push_telemetry(path, value):
    now = time.time()
    if now - last_push.get(path, 0) < 1:
        return
    last_push[path] = now

    db.reference(path).set({
        "value": value,
        "time": datetime.utcnow().isoformat()
    })

def log_telemetry():
    if "GLOBAL_POSITION_INT" in latest:
        m = latest["GLOBAL_POSITION_INT"]
        push_telemetry("drones/delivery/lat", m.lat/1e7)
        push_telemetry("drones/delivery/lon", m.lon/1e7)
        push_telemetry("drones/delivery/alt", m.relative_alt/1000)

    if "SYS_STATUS" in latest:
        push_telemetry("drones/delivery/battery", latest["SYS_STATUS"].battery_remaining)

# =====================================================
# Flight control helpers
# =====================================================
def set_mode(mode):
    mode_id = master.mode_mapping()[mode]
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id
    )

    for _ in range(10):
        if master.flightmode == mode:
            return True
        time.sleep(0.5)
    print("⚠️ Mode change failed:", mode)
    return False


def get_position():
    msg = latest.get("GLOBAL_POSITION_INT")
    if not msg:
        return None,None,None
    return msg.lat/1e7, msg.lon/1e7, msg.relative_alt/1000

def low_battery():
    msg = latest.get("SYS_STATUS")
    return msg and msg.battery_remaining < 20

def goto(lat, lon, alt):
    master.mav.set_position_target_global_int_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111110000,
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


def arm_and_takeoff(alt):
    print("🛫 Arming and taking off")

    while True:
        update_msgs()
        msg = latest.get("GLOBAL_POSITION_INT")
        if msg and msg.lat != 0 and msg.lon != 0:
            break
        print("⏳ Waiting for valid GPS fix...")
        time.sleep(1)


    # Set GUIDED
    if not set_mode("GUIDED"):
        print("❌ Failed to enter GUIDED mode")
        return
    time.sleep(1)


    while True:
        update_msgs()
        if "GLOBAL_POSITION_INT" in latest:
            break
        print("⏳ Waiting for GPS lock...")
        time.sleep(1)


    print("📡 GPS lock acquired")

    # Arm
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )

    time.sleep(2)

    # Takeoff
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, alt
    )

    # ⏳ Wait until altitude reached
    while True:
        update_msgs()
        _, _, h = get_position()
        if h and h > alt - 1:
            break
        print("⏳ Climbing:", h)
        time.sleep(1)
    print("✈️ Reached cruise altitude")




# =====================================================
# 🚀 MAIN LOOP
# =====================================================

# =====================================================
print("🚀 Delivery Drone Active")
arm_and_takeoff(CRUISE_ALT)


while True:
    update_msgs()
    log_telemetry()

    # ---------- Safety ----------
    if low_battery():
        print("🔋 Low battery → RTL")
        set_mode("RTL")
        break

    # ---------- Current position ----------
    clat, clon, alt = get_position()
    if clat is None:
        time.sleep(0.2)
        continue

    # ---------- Get targets ----------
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

    # ---------- Fly to target ----------
    goto(lat, lon, CRUISE_ALT)
    while True:
        update_msgs()
        clat, clon, _ = get_position()
        if clat is not None and haversine(clat, clon, lat, lon) < 2:

            break
        time.sleep(0.5)

    # ---------- Descend ----------
    print("⬇️ Descending")
    goto(lat, lon, DROP_ALT)
    while True:
        update_msgs()
        _, _, h = get_position()
        if h and h < DROP_ALT + 0.5:
            break
        time.sleep(0.3)

    # ---------- Drop ---------
    print("⏸️ Stabilizing before drop")
    time.sleep(3)

    # 🔒 SAFETY: re-check target still valid before dropping
    t2 = targets_ref.child(key).get()
    if not t2 or t2["status"] != "delivering":
        print("⚠️ Target cancelled — skipping drop")
        continue

    drop_package()




    # ---------- Climb ----------
    goto(lat, lon, SAFE_ALT)
    while True:
        update_msgs()
        _, _, h = get_position()
        if h and h > SAFE_ALT - 0.5:
            break
        time.sleep(0.3)

    # ---------- Mark delivered ----------
    targets_ref.child(key).update({
        "status": "delivered",
        "time": datetime.utcnow().isoformat()
    })

    delivered_count += 1
    print(f"✅ Delivered {delivered_count}/{MAX_PACKETS}")

    # ---------- If container empty ----------
    if delivered_count >= MAX_PACKETS:
        print("📦 Container empty → Returning home")
        set_mode("RTL")

        # Wait until landed
        while True:
            update_msgs()
            msg = latest.get("GLOBAL_POSITION_INT")
            if msg and msg.relative_alt < 300:

                break
            time.sleep(1)

        print("🏠 Home reached — waiting for new orders")

        # Wait for new pending targets
        while True:
            targets = targets_ref.get()
            found = False

            if targets:
                for t in targets.values():
                    if t["status"] == "pending":
                        found = True
                        break

            if found:
                print("📦 New orders received — restarting mission")
                delivered_count = 0
                arm_and_takeoff(CRUISE_ALT)

                time.sleep(3)
                break

            time.sleep(3)
