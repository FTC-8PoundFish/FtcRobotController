import json, sys
d = sys.argv[1]
start = int(open(d + "/sync.txt").read().split()[1])
rows = []
for line in open(d + "/telemetry.jsonl"):
    o = json.loads(line); m = o["msg"]
    if m.get("type") != "RECEIVE_TELEMETRY": continue
    for p in m["telemetry"]:
        dt = p.get("data") or {}
        if "velocity" not in dt: continue
        rows.append((p["timestamp"], o["mac_ms"], float(dt["target"]), float(dt["velocity"]), float(dt["current (A)"]), dt.get("Feeding"), dt.get("Shots")))
# robot clock -> Mac clock offset: robot timestamps are taken before sending, so use the minimum (mac - robot) delay.
off = min(r[1] - r[0] for r in rows)
seen = set(); out = []
for r in rows:
    if r[0] in seen: continue
    seen.add(r[0]); out.append(r)
out.sort()
with open(d + "/telemetry.csv", "w") as f:
    f.write("video_s,target,velocity,amps,feeding\n")
    for r in out:
        f.write("%.3f,%.0f,%.0f,%.2f,%s\n" % ((r[0] + off - start) / 1000, r[2], r[3], r[4], r[5]))
print("rows", len(out), "robot->mac offset ms", off, "median delay", sorted(r[1]-r[0] for r in rows)[len(rows)//2] - off)
print("last Shots:", out[-1][6])
# summarize
prev = None
for r in out:
    t = (r[0] + off - start) / 1000
    key = (r[2] > 0, r[5])
    if key != prev: print("%.2fs target %.0f feeding %s vel %.0f" % (t, r[2], r[5], r[3])); prev = key
