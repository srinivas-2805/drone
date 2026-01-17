
import time
import math
from pymavlink import mavutil
from fastkml import kml
from shapely.geometry import Polygon, Point, LineString, shape
from shapely.ops import transform

#added after checking sitl
import xml.etree.ElementTree as ET
from shapely.geometry import Polygon
import threading

# import shapely.ops

import pyproj

#python3 -m venv venv
#source venv/bin/activate

# -----------------------------
# ✅ Drone Connection
# -----------------------------
print("[INFO] Connecting to vehicle on UDP...")
master = mavutil.mavlink_connection('udp:0.0.0.0:14550')
master.wait_heartbeat()
print(f"[INFO] Connected to system {master.target_system}, component {master.target_component}")



# -----------------------------
# ✅ Extract Polygon from KML
# -----------------------------
# def extract_polygon_from_kml(kml_file):
#     with open(kml_file, 'rb') as f:
#         doc = f.read()

#     k = kml.KML()
#     k.from_string(doc)
#     features = list(k.features())
#     if not features:
#         raise Exception("No Document found in KML")

#     document = list(features)[0]
#     placemarks = list(document.features())
#     if not placemarks:
#         raise Exception("No Placemark found in Document")

#     placemark = placemarks[0]
#     geom = placemark.geometry
#     print(f"[DEBUG] Detected geometry type: {type(geom).__name__}")

#     geom = shape(geom)

#     if not isinstance(geom, Polygon):
#         raise Exception("KML does not contain a Polygon geometry")

#     coords = list(geom.exterior.coords)
#     if len(coords) < 4:
#         raise Exception("A polygon requires at least 4 coordinates.")

#     print(f"[INFO] Polygon has {len(coords)} points")
#     print(f"[DEBUG] Polygon bounds: {geom.bounds}")
#     return geom

#added after checking in sitl and the upper version is correct for real drone

# def extract_polygon_from_kml(kml_file):
#     tree = ET.parse(kml_file)
#     root = tree.getroot()

#     # KML namespace (Google Earth, QGIS, etc)
#     ns = {"kml": "http://www.opengis.net/kml/2.2"}

#     # Find Polygon coordinates anywhere in the file
#     coords = root.find(".//kml:Polygon/kml:outerBoundaryIs/kml:LinearRing/kml:coordinates", ns)

#     if coords is None:
#         raise Exception("No Polygon found in KML")

#     points = []
#     for c in coords.text.strip().split():
#         lon, lat, *_ = c.split(",")
#         points.append((float(lon), float(lat)))

#     polygon = Polygon(points)

#     print(f"[INFO] Polygon loaded with {len(points)} points")
#     print(f"[DEBUG] Bounds: {polygon.bounds}")

#     return polygon

def extract_polygon_from_kml(kml_file):
    tree = ET.parse(kml_file)
    root = tree.getroot()

    ns = {"kml": "http://www.opengis.net/kml/2.2"}

    coords = root.find(
        ".//kml:Placemark/kml:Polygon/kml:outerBoundaryIs/kml:LinearRing/kml:coordinates",
        ns
    )

    if coords is None:
        raise Exception("No polygon coordinates found in KML")

    points = []
    for c in coords.text.strip().split():
        lon, lat, *_ = c.split(",")
        points.append((float(lon), float(lat)))

    polygon = Polygon(points)

    print(f"[INFO] Polygon loaded with {len(points)} points")
    print(f"[DEBUG] Bounds: {polygon.bounds}")

    return polygon


# -----------------------------
# ✅ Generate Waypoints in Polygon
# -----------------------------
def generate_scan_path(polygon, scan_spacing=30):
    # Auto-detect UTM zone based on centroid
    centroid = polygon.centroid
    utm_zone = int((centroid.x + 180) / 6) + 1
    is_northern = centroid.y >= 0
    epsg_code = 32600 + utm_zone if is_northern else 32700 + utm_zone

    wgs84 = pyproj.CRS('EPSG:4326')
    utm = pyproj.CRS.from_epsg(epsg_code)
    print(f"[DEBUG] Using UTM zone EPSG:{epsg_code}")

    project = pyproj.Transformer.from_crs(wgs84, utm, always_xy=True).transform
    unproject = pyproj.Transformer.from_crs(utm, wgs84, always_xy=True).transform

    poly_m = transform(project, polygon)
    minx, miny, maxx, maxy = poly_m.bounds

    waypoints_m = []
    y = miny
    flip = False
    while y <= maxy:
        line = LineString([(minx, y), (maxx, y)])
        clipped = poly_m.intersection(line)
        if clipped.is_empty:
            y += scan_spacing
            continue
        if isinstance(clipped, LineString):
            coords = list(clipped.coords)
            if flip:
                coords.reverse()
            waypoints_m.extend(coords)
        elif hasattr(clipped, 'geoms'):
            segments = list(clipped.geoms)
            segments.sort(key=lambda seg: seg.bounds[0])
            for seg in segments:
                coords = list(seg.coords)
                if flip:
                    coords.reverse()
                waypoints_m.extend(coords)
        y += scan_spacing
        flip = not flip

    # ✅ Fixed line here (no longer calls 'transform' as a list)
    waypoints_latlon = [Point(*unproject(pt[0], pt[1])) for pt in waypoints_m]
    result = [(pt.y, pt.x, 10) for pt in waypoints_latlon]

    print(f"[INFO] Generated {len(result)} waypoints inside area")
    return result

# -----------------------------
# ✅ Upload Waypoints
# -----------------------------
# def send_waypoints(waypoints):
#     print("[INFO] Clearing previous mission...")
#     master.waypoint_clear_all_send()
#     time.sleep(1)

#     total = len(waypoints)
#     print(f"[INFO] Sending {total + 1} mission items (1 TAKEOFF + {total} WAYPOINTS)...")
#     master.waypoint_count_send(total + 3)

#     # TAKEOFF (seq 0)
#     msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
#     if msg.seq != 0:
#         raise Exception(f"[ERROR] Expected MISSION_REQUEST seq 0, got {msg.seq}")
#     lat, lon, _ = waypoints[0]
#     master.mav.mission_item_send(
#         master.target_system,
#         master.target_component,
#         0,
#         mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
#         mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
#         1, 1, 0, 0, 0, 0,
#         lat, lon, 10
#     )
#     print(f"[✓] Sent TAKEOFF: lat={lat:.6f}, lon={lon:.6f}, alt=10")

#     # WAYPOINTS
#     for i, (lat, lon, alt) in enumerate(waypoints):
#         msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
#         if msg.seq != i + 1:
#             print(f"[WARN] Expected MISSION_REQUEST seq {i+1}, got {msg.seq}")
#         master.mav.mission_item_send(
#             master.target_system,
#             master.target_component,
#             i + 1,
#             mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
#             mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
#             0, 1, 0, 0, 0, 0,
#             lat, lon, alt
#         )
#         print(f"[✓] Sent WP {i+1}: {lat:.6f}, {lon:.6f}, alt={alt}")
       

#      # -----------------------------
#     # RTL
#     # -----------------------------
#     msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
#     seq = len(waypoints) + 1

#     master.mav.mission_item_send(
#         master.target_system,
#         master.target_component,
#         seq,
#         mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
#         mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
#         0, 1, 0, 0, 0, 0,
#         0, 0, 0
#     )
#     print("[✓] Sent RTL")  

#      # -----------------------------
#     # LAND
#     # -----------------------------
#     msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
#     seq = len(waypoints) + 2

#     home = master.recv_match(type='HOME_POSITION', blocking=True)
#     home_lat = home.latitude / 1e7
#     home_lon = home.longitude / 1e7

#     master.mav.mission_item_send(
#         master.target_system,
#         master.target_component,
#         seq,
#         mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
#         mavutil.mavlink.MAV_CMD_NAV_LAND,
#         0, 1, 0, 0, 0, 0,
#         home_lat, home_lon, 0
#     )
#     print("[✓] Sent LAND")

#     # -----------------------------
#     # ACK
#     # -----------------------------
#     ack = master.recv_match(type='MISSION_ACK', blocking=True)
#     print(f"[✅] Mission upload success: {ack.type}")


#     print("[INFO] Waiting for MISSION_ACK...")
#     ack = master.recv_match(type='MISSION_ACK', blocking=True)
#     print(f"[✅] MISSION_ACK received: {ack.type}")


def send_waypoints(waypoints):
    print("[INFO] Clearing previous mission...")
    master.waypoint_clear_all_send()
    time.sleep(1)

    total = len(waypoints)
    master.waypoint_count_send(total + 3)   # TAKEOFF + WPs + RTL + LAND

    # -----------------------------
    # TAKEOFF
    # -----------------------------
    msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
    lat, lon, _ = waypoints[0]

    master.mav.mission_item_send(
        master.target_system,
        master.target_component,
        0,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        1, 1, 0, 0, 0, 0,
        lat, lon, 18
    )
    print("[✓] Sent TAKEOFF")

    # -----------------------------
    # WAYPOINTS
    # -----------------------------
    for i, (lat, lon, alt) in enumerate(waypoints):
        msg = master.recv_match(type='MISSION_REQUEST', blocking=True)

        master.mav.mission_item_send(
            master.target_system,
            master.target_component,
            i + 1,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 1, 0, 0, 0, 0,
            lat, lon, alt
        )
        print(f"[✓] Sent WP {i+1}")

    # -----------------------------
    # RTL
    # -----------------------------
    msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
    seq = len(waypoints) + 1

    master.mav.mission_item_send(
        master.target_system,
        master.target_component,
        seq,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
        0, 1, 0, 0, 0, 0,
        0, 0, 0
    )
    print("[✓] Sent RTL")

    # -----------------------------
    # LAND
    # -----------------------------
    msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
    seq = len(waypoints) + 2

    home = master.recv_match(type='HOME_POSITION', blocking=True)
    home_lat = home.latitude / 1e7
    home_lon = home.longitude / 1e7

    master.mav.mission_item_send(
        master.target_system,
        master.target_component,
        seq,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0, 1, 0, 0, 0, 0,
        home_lat, home_lon, 0
    )
    print("[✓] Sent LAND")

    # -----------------------------
    # ACK
    # -----------------------------
    ack = master.recv_match(type='MISSION_ACK', blocking=True)
    print(f"[✅] Mission upload success: {ack.type}")


    # -----------------------------
# 🧠 ARM & START MISSION
# -----------------------------

def arm_vehicle():
    print("[INFO] Arming drone...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0
    )

    master.motors_armed_wait()
    print("[✅] Drone armed")

def set_auto_mode():
    print("[INFO] Setting AUTO mode...")
    master.set_mode_auto()
    time.sleep(2)
    print("[✅] AUTO mode enabled")

def start_mission():
    print("[INFO] Starting mission...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_MISSION_START,
        0,
        0, 0, 0, 0, 0, 0, 0
    )
    print("[🚀] Mission started")

def set_speed(speed_mps):
    print(f"[INFO] Setting speed to {speed_mps:.2f} m/s")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
        0,
        0,          # 0 = ground speed
        speed_mps,  # m/s
        -1, 0, 0, 0, 0
    )

def takeoff_guided(alt):
    print("[INFO] Switching to GUIDED mode...")
    master.set_mode('GUIDED')
    time.sleep(2)

    arm_vehicle()

    print(f"[INFO] Taking off to {alt} meters...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0, alt
    )

    # Wait until altitude is reached
    while True:
        msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        alt_now = msg.relative_alt / 1000.0
        print(f"[ALT] {alt_now:.1f} m")

        if alt_now >= alt * 0.9:
            print("[✓] Takeoff altitude reached")
            break

        time.sleep(0.5)


# -----------------------------
# 🛡️ Configure Autopilot Failsafes
# -----------------------------
def set_param(name, value):
    master.mav.param_set_send(
        master.target_system,
        master.target_component,
        name.encode('utf-8'),
        float(value),
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )
    time.sleep(0.2)

def configure_failsafes():
    print("[INFO] Configuring ArduPilot failsafes...")

    # Battery failsafe
    set_param("BATT_FS_LOW_ACT", 1)     # RTL
    set_param("BATT_FS_CRT_ACT", 1)     # RTL
    set_param("BATT_LOW_VOLT", 10.5)    # adjust for your battery
    set_param("BATT_CRT_VOLT", 9.9)

    # RC failsafe
    set_param("FS_THR_ENABLE", 1)       # enable
    set_param("FS_THR_VALUE", 975)      # PWM threshold
    set_param("FS_THR_ACTION", 1)       # RTL

    # GCS failsafe
    set_param("FS_GCS_ENABLE", 1)       # RTL

    # EKF failsafe
    set_param("FS_EKF_ACTION", 1)       # RTL

    # Geofence
    set_param("FENCE_ENABLE", 1)
    set_param("FENCE_ACTION", 1)        # RTL

    print("[✅] ArduPilot failsafes armed")



def monitor_failsafe():
    print("[INFO] Failsafe monitor running...")

    while True:
        msg = master.recv_match(blocking=False)
        if not msg:
            time.sleep(0.1)
            continue

        msg_type = msg.get_type()

        # Battery
        if msg_type == "SYS_STATUS":
            if msg.battery_remaining is not None and msg.battery_remaining < 20:
                print("[⚠️] LOW BATTERY → RTL")
                master.set_mode_rtl()

        # EKF
        if msg_type == "EKF_STATUS_REPORT":
            if msg.flags < 0x1F:
                print("[⚠️] EKF FAILURE → LOITER")
                master.set_mode_loiter()

        # Link / Autopilot health
        if msg_type == "HEARTBEAT":
            if msg.system_status == mavutil.mavlink.MAV_STATE_CRITICAL:
                print("[⚠️] SYSTEM CRITICAL → RTL")
                master.set_mode_rtl()

        time.sleep(0.2)






# -----------------------------
# ✅ Main Execution
# -----------------------------
if __name__ == "__main__":
    try:
        configure_failsafes()
        threading.Thread(target=monitor_failsafe, daemon=True).start()
        polygon = extract_polygon_from_kml("waypoints.kml")
        waypoints = generate_scan_path(polygon, scan_spacing=8)
        if not waypoints:
            raise Exception("No waypoints generated.")
        send_waypoints(waypoints)


        set_speed(8.33)   # 30 km/h

          # Lock Home position for RTL
        master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_HOME,
        0,
        1, 0, 0, 0, 0, 0, 0
        )
        print("Home position locked for RTL")

        takeoff_guided(10) 
        # RTL stabilization (prevents sideways drift)
        print("[INFO] Preparing RTL behavior...")

        # Slow down for clean RTL
        master.mav.command_long_send(
             master.target_system,
             master.target_component,
             mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
             0,
             0,      # ground speed
             3,      # slow speed
            -1, 0, 0, 0, 0
        )
        time.sleep(3)

    #     # Lock yaw so RTL turn is clean
    #     master.mav.command_long_send(
    #          master.target_system,
    #          master.target_component,
    #          mavutil.mavlink.MAV_CMD_CONDITION_YAW,
    #          0,
    #          0, 0, 1, 0, 0, 0, 0
    #    )
        time.sleep(1)

        set_auto_mode()
        start_mission()

  
    except Exception as e:
        print(f"[❌] Error: {e}")
