#!/usr/bin/env python3
"""M3 Stage 3A.3: summarise rider_muscle_isolation.gd CSVs.  usage: rider_muscle_isolation_analyze.py <dir> <t0> <t1> [side]
Metrics over (t0, t1]: elbow rate RMS about its mean, its 3-20 Hz and >=20 Hz parts, dominant frequency, angle peak-to-peak,
shoulder / wrist relative-rate std, p95 errors, antagonist overlap (both tensions > 5 N) and phases at the dominant frequency
(degrees; negative = the second signal lags). Needs numpy."""
import csv, glob, os, sys
import numpy as np

def load(path):
    rows = list(csv.reader(open(path)))
    a = np.array(rows[1:], float)
    return {k: a[:, i] for i, k in enumerate(rows[0])}

def main(folder, t0, t1, s="r"):
    out = csv.writer(sys.stdout)
    out.writerow("run rate_rms band3_20 band20up f_hz angle_pp shoulder_w wrist_w shoulder_p95 wrist_p95 flex_N ext_N overlap_frac ph_cmd_act ph_act_tension ph_flex_ext ph_tension_angle".split())
    for path in sorted(glob.glob(folder + "/*.csv")):
        d = load(path)
        w = (d["t"] > t0) & (d["t"] <= t1)
        dt = d["t"][1] - d["t"][0]
        get = lambda k: d[s + "_" + k][w]
        rate = get("rate") - get("rate").mean()
        spec = lambda x: np.fft.rfft(x - x.mean())
        f = np.fft.rfftfreq(len(rate), dt)
        X = spec(rate)
        band = lambda a, b: np.sqrt(2 * np.sum(np.abs(X[(f >= a) & (f < b)]) ** 2)) / len(rate)
        k = np.argmax(np.abs(X) * (f >= 0.5))
        # phases from the muscle that is more active
        m = "flex" if get("flex_N").std() >= get("ext_N").std() else "ext"
        def phase(a, b):
            A, B = spec(a)[k], spec(b)[k]
            return "" if min(abs(A), abs(B)) < 1e-9 else round(float(np.degrees(np.angle(B / A))))
        out.writerow([os.path.basename(path)[:-4]] + ["%.4f" % v for v in (np.sqrt(np.mean(rate ** 2)), band(3, 20), band(20, 1e9), f[k], np.ptp(get("angle")),
            get("sh_rate").std(), get("wr_rate").std(), np.percentile(get("sh_err"), 95), np.percentile(get("wr_err"), 95), get("flex_N").mean(), get("ext_N").mean(),
            np.mean((get("flex_N") > 5) & (get("ext_N") > 5)))]
            + [phase(get(m + "_cmd"), get(m + "_act")), phase(get(m + "_act"), get(m + "_N")), phase(get("flex_N"), get("ext_N")), phase(get(m + "_N"), get("angle"))])

if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), *sys.argv[4:5])
