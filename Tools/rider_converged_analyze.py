#!/usr/bin/env python3
"""Stage 3B-b.2 analysis. Reads only committed files and takes every threshold from criteria.json (numpy, matplotlib).
  python3 Tools/rider_converged_analyze.py [out_dir]      (run from the repository root)"""
import csv, io, json, lzma, pathlib, re, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

B1 = pathlib.Path("Tests/sensitivity_b1")
B2 = pathlib.Path("Tests/converged_baseline_b2")
SPEEDS, PHASES = (5, 8), (2900, 2950, 3000, 3050, 3100)
LADDER = {120: (5, 10, 20, 40, 80, 160, 240, 320), 240: (10, 40, 80, 160, 240, 320)}
JOINTS = ["hip_r", "hip_l", "knee_r", "knee_l", "ankle_r", "ankle_l", "lumbar", "neck", "shoulder_r", "shoulder_l", "elbow_r", "elbow_l", "wrist_r", "wrist_l"]
_cache = {}


def path_of(v, hz, it, h, a=3000):
    """Raw file of a configuration, or None if it was not run."""
    names = [B2 / "raw" / ("v%d_i%d-%d_h%03d_a%d.csv.xz" % (v, hz, it, h, a))]
    old = {(120, 10): "ref", (120, 40): "it40", (240, 10): "dt240"}.get((hz, it))
    if old:
        names.append(B1 / "raw" / ("v%d_%s_h%03d_a%d_normal.csv.xz" % (v, old, h, a)))
    names.append(B2 / "raw" / ("v%d_sweep%d-%d_h%03d_a%d_normal.csv.xz" % (v, hz, it, h, a)))
    return next((p for p in names if p.exists()), None)


def meta_of(p):
    stem = p.name[:-len(".csv.xz")]
    if p.parent.parent == B2:
        return json.loads((B2 / "manifest.json").read_text())["runs"][stem]
    return json.loads((p.parent / (stem + ".json")).read_text())


def load(p):
    if p not in _cache:
        lines = io.StringIO(lzma.decompress(p.read_bytes()).decode())
        keys = lines.readline().strip().split(",")
        a = np.loadtxt(lines, delimiter=",")
        _cache[p] = {k: a[:, i] for i, k in enumerate(keys)}
    return _cache[p]


def window_of(v, a):
    """The Stage 3B-b.1 physical-time window of this speed and phase (from the 120 Hz / 10 iteration bump run)."""
    return json.loads((B1 / "raw" / ("v%d_ref_h050_a%d_normal.json" % (v, a))).read_text())["window"]


def centred(d, body, width):
    t, vy = d["t"], d["d_%s_vel_y" % body]
    return (np.interp(t + width / 2, t, vy) - np.interp(t - width / 2, t, vy)) / width


def between(d, t0, t1):
    return (d["t"] >= t0 - 1e-9) & (d["t"] <= t1 + 1e-9)


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def norm(d, stem, k):
    return np.sqrt(sum(d[stem + "_" + c][k] ** 2 for c in "xyz"))


def metrics(d, meta, w):
    k = between(d, *w)
    dt = meta["dt"]
    m = {}
    for body in ("torso", "pelvis", "chassis"):
        h = d[body + "_ay50"][k]
        m[body + "_ay50_hist_peak"], m[body + "_ay50_hist_rms"] = float(np.abs(h).max()), rms(h)
        for ms in (50, 100, 200):
            a = centred(d, body, ms / 1000)[k]
            m["%s_a%d_peak" % (body, ms)], m["%s_a%d_rms" % (body, ms)] = float(np.abs(a).max()), rms(a)
    m["joint_poserr_max_mm"] = float(d["d_joint_poserr_max"][k].max() * 1000)
    m["joint_velerr_rms"] = rms(d["d_joint_velerr_max"][k])
    m["grip_velerr_rms"] = max(rms(d["d_%sgrip_%s_velerr" % (g, s)][k]) for g in ("hand", "foot") for s in "rl")
    loads = {"seat": norm(d, "d_seat_impulse", k) / dt}
    for s in "rl":
        loads["hand_%s_force" % s] = d["hand_%s_force" % s][k]
        loads["peg_%s_load" % s] = d["peg_%s_load" % s][k]
        loads["footgrip_%s_force" % s] = d["d_footgrip_%s_force" % s][k]
        loads["pegcontact_%s_force" % s] = norm(d, "d_pegcontact_%s_impulse" % s, k) / dt
        m["peg_%s_vertical_min" % s] = float(d["peg_%s_vertical" % s][k].min())
        m["hand_%s_torque_peak" % s] = float(d["hand_%s_torque" % s][k].max())
    for name, x in loads.items():
        m[name + "_peak"], m[name + "_mean"] = float(x.max()), float(x.mean())
    for j in JOINTS:
        tau, err = norm(d, "d_%s_torque" % j, k), norm(d, "d_%s_errv" % j, k)
        m["act_%s_torque_rms" % j], m["act_%s_torque_peak" % j], m["act_%s_err_rms" % j] = rms(tau), float(tau.max()), rms(err)
        m["act_%s_requested_rms" % j] = rms(norm(d, "d_%s_requested" % j, k))
    # Reported, not part of the criteria.
    for key in ("front_load", "rear_load", "speed", "roll", "pitch", "yaw"):
        m[key + "_absmax"] = float(np.abs(d[key][k]).max())
    m["chassis_angvel_rms"] = rms(norm(d, "d_chassis_angvel", k))
    f = meta["faults"]
    m["released"] = float(((d["hands"] < 2) | (d["feet"] < 2)).sum())
    m["saturated_steps"] = float((d["saturated"] > 0).sum())
    m["saturated_steps_in_window"] = float((d["saturated"][k] > 0).sum())
    m["gain_limited_steps"] = float(sum(d[c].sum() for c in d if c.endswith("_gain_limited")))
    m["actuator_faults"] = float(f["actuator_faults"])
    m["numerical_fault"] = float(bool(f["numerical_fault"]))
    m["rejected_steps"] = float(f["rejected_steps"])
    m["missing_steps"] = float(f["expected_steps"] - f["completed_steps"])
    return m


def run_metrics(v, hz, it, h, a=3000):
    p = path_of(v, hz, it, h, a if h else 3000)
    return None if p is None else metrics(load(p), meta_of(p), window_of(v, a))


def compare(low, high, rules):
    """Every metric matching a rule: stable when |low - high| <= max(abs, rel * |high|)."""
    out = []
    for rule in rules:
        for name in sorted(high):
            if re.search(rule["metrics"], name):
                allowed = max(rule["abs"], rule["rel"] * abs(high[name]))
                out.append({"metric": name, "low": low[name], "high": high[name], "allowed": allowed, "pass": abs(low[name] - high[name]) <= allowed})
    return out


def stability(criteria, low_it, high_it):
    out = []
    for v in SPEEDS:
        for hz in (120, 240):
            for h in (0, 50):
                low, high = run_metrics(v, hz, low_it, h), run_metrics(v, hz, high_it, h)
                for group, rules in criteria["groups"].items():
                    r = rules.get("both", []) + rules.get("bump" if h else "flat", [])
                    out += [{"speed": v, "hz": hz, "height_mm": h, "levels": "%d-%d" % (low_it, high_it), "group": group, **c} for c in compare(low, high, r)]
    return out


def timestep(criteria):
    rule = [criteria["timestep"]]
    out = []
    for v in SPEEDS:
        for it in (10, 40, 80, 160, 240, 320):
            for a in (PHASES if it in (10, 40, 160) else (3000,)):
                for h in (0, 50):
                    if not h and a != 3000:
                        continue
                    x, y = run_metrics(v, 120, it, h, a), run_metrics(v, 240, it, h, a)
                    if x is None or y is None:
                        continue
                    out += [{"speed": v, "iterations": it, "height_mm": h, "approach_ms": a, **c} for c in compare(x, y, rule)]
    return out


def operational(criteria):
    op = criteria["operational"]
    out = {"nonzero_at_160": [], "phase_spread": [], "flat_ripple": []}
    for v in SPEEDS:
        for hz in (120, 240):
            for h, a in [(0, 3000)] + [(50, a) for a in PHASES]:
                m = run_metrics(v, hz, 160, h, a)
                bad = {k: m[k] for k in op["zero_at_160_in_every_run"] if m[k]}
                if bad:
                    out["nonzero_at_160"].append({"speed": v, "hz": hz, "height_mm": h, "approach_ms": a, **bad})
        for name in op["phase_spread_metrics"]:
            x = [run_metrics(v, 120, 160, 50, a)[name] for a in PHASES]
            s = (max(x) - min(x)) / float(np.median(x))
            out["phase_spread"].append({"speed": v, "metric": name, "fraction": s, "pass": s <= op["max_phase_spread_fraction_at_120_160"]})
        d = load(path_of(v, 120, 160, 0))
        r = rms(centred(d, "torso", 0.05)[between(d, 1.5, 5.0)])
        out["flat_ripple"].append({"speed": v, "rms": r, "pass": r <= op["max_flat_torso_a50_rms_window_1.5_to_5.0_s"]})
    return out


def bump_vs_flat():
    out = []
    for v in SPEEDS:
        for hz in (120, 240):
            for it in LADDER[hz]:
                pb, pf = path_of(v, hz, it, 50), path_of(v, hz, it, 0)
                if pb is None or pf is None:
                    continue
                b, f = load(pb), load(pf)
                w = window_of(v, 3000)
                e = {"speed": v, "hz": hz, "iterations": it}
                for label, (t0, t1) in (("pre", (w[0] - 1.0, w[0])), ("window", w), ("post", (w[1], 5.5 - 0.1))):
                    for name, d in (("bump", b), ("flat", f)):
                        a = centred(d, "torso", 0.05)[between(d, t0, t1)]
                        e["%s_%s_rms" % (name, label)], e["%s_%s_peak" % (name, label)] = rms(a), float(np.abs(a).max())
                    diff = (centred(b, "torso", 0.05) - np.interp(b["t"], f["t"], centred(f, "torso", 0.05)))[between(b, t0, t1)]
                    e["difference_%s_rms" % label], e["difference_%s_peak" % label] = rms(diff), float(np.abs(diff).max())
                k = between(f, 1.5, 5.0)
                a = centred(f, "torso", 0.05)[k]
                spec = np.abs(np.fft.rfft((a - a.mean()) * np.hanning(len(a))))
                freq = np.fft.rfftfreq(len(a), 1.0 / hz)
                i = 1 + int(spec[1:].argmax())
                e["flat_rms_1p5_5s"], e["flat_dominant_hz"] = rms(a), float(freq[i])
                band = (freq >= 14) & (freq <= 18)
                e["flat_14_18hz_amplitude"] = float(2 * spec[band].max() / np.hanning(len(a)).sum())
                out.append(e)
    return out


def saturation_and_limits():
    limits = json.loads((B2 / "cost" / "v5_120b.json").read_text())[0]["hinge_limits"]
    sat, margin = [], []
    for v in SPEEDS:
        for hz in (120, 240):
            for it in LADDER[hz]:
                for h in (0, 50):
                    p = path_of(v, hz, it, h)
                    if p is None:
                        continue
                    d = load(p)
                    t = d["t"][d["saturated"] > 0]
                    joints = {j: int(d["d_%s_saturated" % j].sum()) for j in JOINTS if d["d_%s_saturated" % j].any()}
                    sat.append({"speed": v, "hz": hz, "iterations": it, "height_mm": h, "steps": len(t), "first_s": float(t[0]) if len(t) else "",
                                "last_s": float(t[-1]) if len(t) else "", "joints": json.dumps(joints)})
                    e = {"speed": v, "hz": hz, "iterations": it, "height_mm": h}
                    for j, (lo, hi) in limits.items():
                        x = d[j + "_angle"][between(d, *window_of(v, 3000))]
                        e[j + "_margin_rad"] = float(np.minimum(x - lo, hi - x).min())
                    margin.append(e)
    return sat, margin


def cost():
    groups = {}
    for p in sorted((B2 / "cost").glob("*.json")):
        for c in json.loads(p.read_text()):
            groups.setdefault((int(c["speed"]), int(c["hz"]), int(c["iterations"])), []).append(c)
    return [{"speed": k[0], "hz": k[1], "iterations": k[2], "samples": len(g), "median_ms": float(np.mean([c["median_ms"] for c in g])),
             "p95_ms": float(np.mean([c["p95_ms"] for c in g])), "real_time_budget_ms": 1000.0 / k[1],
             "median_over_budget": float(np.mean([c["median_ms"] for c in g])) * k[1] / 1000.0} for k, g in sorted(groups.items())]


def table(path, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def per_run_and_summary():
    runs = []
    for v in SPEEDS:
        for hz in (120, 240):
            for it in LADDER[hz]:
                for h, a in [(0, 3000)] + [(50, a) for a in PHASES]:
                    if path_of(v, hz, it, h, a) is not None:
                        runs.append({"speed": v, "hz": hz, "iterations": it, "height_mm": h, "approach_ms": a, **run_metrics(v, hz, it, h, a)})
    summary = []
    for v in SPEEDS:
        for hz in (120, 240):
            for it in LADDER[hz]:
                g = [r for r in runs if (r["speed"], r["hz"], r["iterations"], r["height_mm"]) == (v, hz, it, 50)]
                if len(g) == len(PHASES):
                    for key in list(g[0])[5:]:
                        x = [r[key] for r in g]
                        summary.append({"speed": v, "hz": hz, "iterations": it, "metric": key, "median": float(np.median(x)), "min": min(x), "max": max(x)})
    return runs, summary


def main():
    out = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else B2 / "analysis"
    out.mkdir(parents=True, exist_ok=True)
    criteria = json.loads((B2 / "criteria.json").read_text())
    runs, summary = per_run_and_summary()
    table(out / "per_run.csv", runs)
    table(out / "summary_five_phase.csv", summary)
    primary = stability(criteria, 160, 240)
    table(out / "stability_160_240.csv", primary)
    extended = all(path_of(v, hz, 320, h) for v in SPEEDS for hz in (120, 240) for h in (0, 50))
    if extended:
        table(out / "stability_240_320.csv", stability(criteria, 240, 320))
    table(out / "timestep.csv", timestep(criteria))
    (out / "operational.json").write_text(json.dumps(operational(criteria), indent=1))
    table(out / "bump_vs_flat.csv", bump_vs_flat())
    sat, margin = saturation_and_limits()
    table(out / "saturation.csv", sat)
    table(out / "joint_limit_margin.csv", margin)
    table(out / "cost.csv", cost())
    failed = [c for c in primary if not c["pass"]]
    print("160 vs 240: %d checks, %d failed; 320 runs present: %s" % (len(primary), len(failed), extended))


if __name__ == "__main__":
    main()
