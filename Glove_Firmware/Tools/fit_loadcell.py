#!/usr/bin/env python3
"""Fit R = k*F + b from a LoadCellCalUpper/Lower capture (lab manual Experiment 1).

Usage:
  python3 Tools/fit_loadcell.py FILE [--cell A|B] [--exclude LABEL#N ...] [--mass LABEL#N=KG ...]
                                     [--noise LABEL] [--actual NOMINAL=ACTUAL ...]

Calibration labels: <cycle><u|d><nominal kg>[r|b], e.g. 1u0.5, 1d0.8r.
LABEL#N picks the N-th run with that label (1-based); bare LABEL means all runs.
--mass overrides the mass for a run (e.g. a mislabelled step).
--actual maps a nominal mass to the weighed one (kg).
Forces exclude the hanger: b then contains the hanger. k is unaffected.
"""
import sys, re, argparse, statistics as st

G = 9.81
ap = argparse.ArgumentParser()
ap.add_argument("file")
ap.add_argument("--exclude", nargs="*", default=[])
ap.add_argument("--mass", nargs="*", default=[])
ap.add_argument("--actual", nargs="*", default=[])
ap.add_argument("--noise", default=None, help="label of a hands-off run for noise")
ap.add_argument("--cell", default="", help="A or B for two-cell captures (sample lines DA/DB)")
a = ap.parse_args()

# split the file into runs: each '# <label>: logging' line starts one
runs, cur = [], None
for line in open(a.file, errors="replace"):
    line = line.strip()
    m = re.match(r"# (.+): logging", line)
    if m:
        cur = {"label": m.group(1), "v": []}; runs.append(cur); continue
    p = line.split(",")
    if cur and len(p) == 4 and p[0] == "D" + a.cell.upper() and p[2] == cur["label"]:
        try: cur["v"].append(int(p[3]))
        except ValueError: pass
count = {}
for r in runs:
    count[r["label"]] = count.get(r["label"], 0) + 1
    r["id"] = f'{r["label"]}#{count[r["label"]]}'

def pick(spec, r):
    return spec == r["id"] or spec == r["label"]

actual = {float(k): float(v) for k, v in (s.split("=") for s in a.actual)}
override = [(s.split("=")[0], float(s.split("=")[1])) for s in a.mass]

pts = []
for r in runs:
    m = re.fullmatch(r"(\d)([ud])([\d.]+)([rb]?)", r["label"])
    if not m or len(r["v"]) < 10: continue
    if any(pick(s, r) for s in a.exclude): continue
    kg = float(m.group(3))
    for spec, val in override:
        if pick(spec, r): kg = val
    kg = actual.get(kg, kg)
    v = r["v"]; med = st.median(v)
    pts.append(dict(id=r["id"], cyc=int(m.group(1)), br=m.group(2), kg=kg, F=kg * G,
                    R=st.mean(v), rsd=1.4826 * st.median([abs(x - med) for x in v])))

if len(pts) < 3: sys.exit("not enough calibration points")
F = [p["F"] for p in pts]; R = [p["R"] for p in pts]
mf, mr = st.mean(F), st.mean(R)
k = sum((f - mf) * (r - mr) for f, r in zip(F, R)) / sum((f - mf) ** 2 for f in F)
b = mr - k * mf
Fmax = max(F); FS = abs(k) * Fmax

print(f"points used: {len(pts)}  (F_max = {Fmax:.2f} N, forces exclude hanger)")
print(f"{'run':10} {'br':2} {'kg':>5} {'F (N)':>6} {'mean R':>9} {'resid':>7} {'resid N':>7} {'robSD N':>7}")
for p in pts:
    res = p["R"] - (k * p["F"] + b)
    print(f'{p["id"]:10} {p["br"]:2} {p["kg"]:5.2f} {p["F"]:6.2f} {p["R"]:9.0f} {res:7.0f} {res/k:7.3f} {p["rsd"]/abs(k):7.3f}')

nl = max(abs(p["R"] - (k * p["F"] + b)) for p in pts) / FS * 100
print(f"\nk = {k:.1f} counts/N   (sign {'+' if k > 0 else '-'})")
print(f"b = {b:.0f} counts (zero offset incl. hanger)")
print(f"CAL_FACTOR = {k*0.00981:.3f} counts/g")
print(f"nonlinearity = {nl:.2f} % FS")

for c in sorted({p["cyc"] for p in pts}):
    up = {p["kg"]: p["R"] for p in pts if p["cyc"] == c and p["br"] == "u"}
    dn = {p["kg"]: p["R"] for p in pts if p["cyc"] == c and p["br"] == "d"}
    common = sorted(set(up) & set(dn))
    if common:
        worst = max(common, key=lambda m: abs(up[m] - dn[m]))
        h = abs(up[worst] - dn[worst]) / FS * 100
        print(f"cycle {c}: hysteresis = {h:.2f} % FS (worst at {worst} kg, "
              f"{(dn[worst]-up[worst])/k:+.3f} N down-up)", end="")
    z0 = [p["R"] for p in pts if p["cyc"] == c and p["br"] == "u" and p["kg"] == min(up, default=0)]
    z1 = [p["R"] for p in pts if p["cyc"] == c and p["br"] == "d" and p["kg"] == min(dn, default=0)]
    if z0 and z1:
        print(f"; return-to-zero = {z1[-1]-z0[0]:+.0f} counts ({(z1[-1]-z0[0])/k:+.3f} N)")
    else:
        print()

cycles = sorted({p["cyc"] for p in pts})
if len(cycles) > 1:
    spread = 0
    for br in "ud":
        for m in {p["kg"] for p in pts}:
            vals = [p["R"] for p in pts if p["br"] == br and p["kg"] == m]
            if len(vals) > 1: spread = max(spread, max(vals) - min(vals))
    print(f"repeatability = {spread/FS*100:.2f} % FS ({spread/abs(k):.3f} N)")
else:
    print("repeatability: needs 2+ cycles")

if a.noise:
    for r in runs:
        if pick(a.noise, r):
            v = r["v"]; med = st.median(v)
            rs = 1.4826 * st.median([abs(x - med) for x in v])
            print(f"noise ({r['id']}, n={len(v)}): robust sd = {rs:.1f} counts = {rs/abs(k):.4f} N, "
                  f"p-p = {(max(v)-min(v))/abs(k):.4f} N")
