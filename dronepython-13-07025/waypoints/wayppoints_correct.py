import time
import math
from pymavlink import mavutil
from fastkml import kml
from shapely.geometry import Polygon, Point, LineString, shape
from shapely.ops import transform
import pyproj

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
def extract_polygon_from_kml(kml_file):
    with open(kml_file, 'rb') as f:
        doc = f.read()

    k = kml.KML()
    k.from_string(doc)
    features = list(k.features())
    if not features:
        raise Exception("No Document found in KML")

    document = list(features)[0]
    placemarks = list(document.features())
    if not placemarks:
        raise Exception("No Placemark found in Document")

    placemark = placemarks[0]
    geom = placemark.geometry
    print(f"[DEBUG] Detected geometry type: {type(geom).__name__}")

    geom = shape(geom)

    if not isinstance(geom, Polygon):
        raise Exception("KML does not contain a Polygon geometry")

    coords = list(geom.exterior.coords)
    if len(coords) < 4:
        raise Exception("A polygon requires at least 4 coordinates.")

    print(f"[INFO] Polygon has {len(coords)} points")
    print(f"[DEBUG] Polygon bounds: {geom.bounds}")
    return geom

# -----------------------------
# ✅ Generate Waypoints in Polygon
# -----------------------------
def generate_scan_path(polygon, scan_spacing=25):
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
    result = [(pt.y, pt.x, 30) for pt in waypoints_latlon]

    print(f"[INFO] Generated {len(result)} waypoints inside area")
    return result

# -----------------------------
# ✅ Upload Waypoints
# -----------------------------
def send_waypoints(waypoints):
    print("[INFO] Clearing previous mission...")
    master.waypoint_clear_all_send()
    time.sleep(1)

    total = len(waypoints)
    print(f"[INFO] Sending {total + 1} mission items (1 TAKEOFF + {total} WAYPOINTS)...")
    master.waypoint_count_send(total + 1)

    # TAKEOFF (seq 0)
    msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
    if msg.seq != 0:
        raise Exception(f"[ERROR] Expected MISSION_REQUEST seq 0, got {msg.seq}")
    lat, lon, _ = waypoints[0]
    master.mav.mission_item_send(
        master.target_system,
        master.target_component,
        0,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        1, 1, 0, 0, 0, 0,
        lat, lon, 10
    )
    print(f"[✓] Sent TAKEOFF: lat={lat:.6f}, lon={lon:.6f}, alt=10")

    # WAYPOINTS
    for i, (lat, lon, alt) in enumerate(waypoints):
        msg = master.recv_match(type='MISSION_REQUEST', blocking=True)
        if msg.seq != i + 1:
            print(f"[WARN] Expected MISSION_REQUEST seq {i+1}, got {msg.seq}")
        master.mav.mission_item_send(
            master.target_system,
            master.target_component,
            i + 1,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 1, 0, 0, 0, 0,
            lat, lon, alt
        )
        print(f"[✓] Sent WP {i+1}: {lat:.6f}, {lon:.6f}, alt={alt}")

    print("[INFO] Waiting for MISSION_ACK...")
    ack = master.recv_match(type='MISSION_ACK', blocking=True)
    print(f"[✅] MISSION_ACK received: {ack.type}")

# -----------------------------
# ✅ Main Execution
# -----------------------------
if __name__ == "__main__":
    try:
        polygon = extract_polygon_from_kml("waypoints.kml")
        waypoints = generate_scan_path(polygon, scan_spacing=25)
        if not waypoints:
            raise Exception("No waypoints generated.")
        send_waypoints(waypoints)
    except Exception as e:
        print(f"[❌] Error: {e}")