from fastkml import kml

print("[DEBUG] Creating KML object...")
k = kml.KML()

print("[DEBUG] Checking type of k.features...")
print("type(k.features):", type(k.features))

print("[DEBUG] Trying to call k.features()...")
print(list(k.features()))
