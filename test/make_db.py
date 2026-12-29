"""Rebuilds VORs and waypoints in Resources/navdata.bin; airports and variation are kept.
usage: make_db.py navdata.bin fixes.json.gz navaids.json.gz ourairports-navaids.csv
fixes / navaids: npm packages @squawk/fix-data and @squawk/navaid-data (MIT), which repackage the
FAA 28-day NASR files.  The OurAirports file is used only for Canadian and Mexican VORs."""
import csv, gzip, json, math, struct, sys
b = open(sys.argv[1], "rb").read()
n = struct.unpack_from("<i", b, 4)[0]
head = {b"EFN1": 8, b"EFN2": 12, b"EFN3": 28}[b[:4]]
base = b[head:head + n * 34 + 41 * 73 * 2]
F = json.load(gzip.open(sys.argv[2])); N = json.load(gzip.open(sys.argv[3]))
cycle = F["meta"]["nasrCycleDate"]; assert cycle == N["meta"]["nasrCycleDate"]
T = {"VOR": 0, "VOR/DME": 1, "VOR-DME": 1, "VORTAC": 2}
R = [(r["identifier"], r["lat"], r["lon"], round(r["frequencyMhz"] * 1000), r["name"].title(), T[r["type"]]) for r in N["records"] if r["type"] in T]
us = len(R)
for x in csv.DictReader(open(sys.argv[4], encoding="utf-8")):
    if x["type"] in T and x["iso_country"] in ("CA", "MX"):
        i, la, lo = x["ident"].strip().upper(), float(x["latitude_deg"]), float(x["longitude_deg"])
        if not any(r[0] == i and math.hypot(r[1] - la, r[2] - lo) < .2 for r in R):
            R.append((i, la, lo, int(x["frequency_khz"]), x["name"], T[x["type"]]))
R.sort(key=lambda r: (r[0], r[1]))
i5 = lambda v: round(v * 1e5)
vor = b"".join(struct.pack("<4siii20si", r[0].ljust(4).encode(), i5(r[1]), i5(r[2]), r[3], r[4].encode("ascii", "ignore")[:20].ljust(20), r[5]) for r in R)
U = {"VFR": 0, "WP": 1, "RP": 2, "NRS": 3, "MW": 4, "MR": 5, "RADAR": 6}
W = sorted((r["identifier"], i5(r["lat"]), i5(r["lon"]), U[r["useCode"]], r.get("state") or r["country"]) for r in F["records"] if len(r["identifier"]) <= 5)
fix = b"".join(struct.pack("<5sB2sii", r[0].ljust(5).encode(), r[3], r[4][:2].ljust(2).encode(), r[1], r[2]) for r in W)
open(sys.argv[1], "wb").write(b"EFN3" + struct.pack("<iii12s", n, len(R), len(W), cycle.encode()) + base + vor + fix)
print(cycle, n, "airports", len(R), "VORs (%d FAA)" % us, len(W), "waypoints", sum(r[3] == 0 for r in W), "VFR")
