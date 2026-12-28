#!/usr/bin/env python3
"""Stage 3B-b.1 analysis of Tools/rider_sensitivity_probe.gd output (numpy, matplotlib). Run from the repository root:
  python3 Tools/rider_sensitivity_analyze.py <data_dir> <sweep_dir> <body_replay_dir> <out_dir>"""
import csv, json, sys, hashlib, pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DATA, SWEEP, BODY, OUT = map(pathlib.Path, sys.argv[1:5])
OUT.mkdir(parents=True, exist_ok=True)
PHASE_NAME = {2900: "_phase-100", 2950: "_phase-50", 3000: "", 3050: "_phase+50", 3100: "_phase+100"}


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def physical(p):
    """All columns except the controller-internal ones, which a replay run does not compute."""
    lines = p.read_text().splitlines()
    keep = [i for i, k in enumerate(lines[0].split(",")) if not k.startswith(("d_obs_", "d_plan_", "d_ref_", "d_gain_scale"))]
    return [[r[i] for i in keep] for r in (l.split(",") for l in lines)]


def verify():
    meta = {p.stem: json.loads(p.read_text()) for d in (DATA, SWEEP) for p in d.glob("*.json")}
    res = {"runs": len(meta), "faults": [], "digest_checks": [], "identity": {}}
    for n, m in meta.items():
        f = m["faults"]
        if f["numerical_fault"] or f["rejected_steps"] or f["actuator_faults"] or f["release_reasons"] \
                or f["completed_steps"] != f["expected_steps"]:
            res["faults"].append([n, f])
    for v in (5, 8):
        com = {c["case"]: c["digest"] for c in json.load(open("Tests/bump_baseline_3ba/summary_v%02d.json" % v))["cases"]}
        for n, m in meta.items():
            if m["mode"] != "normal" or int(m["speed"]) != v or "sweep" in n:
                continue
            h, a, cfg = round(m["height"] * 1000), round(m["approach"] * 1000), n.split("_")[1]
            key = "v%02d_h%03d" % (v, h)
            if cfg == "ref":
                key += PHASE_NAME[a] if h else ""
                if h == 0 and a != 3000:
                    continue
            elif a == 3000:
                key += "_" + ("dt240" if cfg == "dt240" else "it40")
            else:
                continue
            if key in com:
                res["digest_checks"].append([n, key, m["base_digest"] == com[key]])
    pairs = {"nobump_2900_vs_3000": [], "replay_own_config": []}
    for p in sorted(DATA.glob("*.csv")):
        n = p.stem
        if "_h000_a2900_" in n:
            pairs["nobump_2900_vs_3000"].append((n, n.replace("_a2900_", "_a3000_")))
        if "_ref_" in n and n.endswith("_replay_ref"):
            pairs["replay_own_config"].append((n, n.replace("replay_ref", "normal")))
        if "_it40_" in n and n.endswith("_replay_it40"):
            pairs["replay_own_config"].append((n, n.replace("replay_it40", "normal")))
    for k in ("nobump_2900_vs_3000", "replay_own_config"):
        res["identity"][k] = {"pairs": len(pairs[k]),
                              "differing": [a for a, b in pairs[k] if (physical(DATA / (a + ".csv")) != physical(DATA / (b + ".csv"))
                              if k == "replay_own_config" else sha(DATA / (a + ".csv")) != sha(DATA / (b + ".csv")))]}
    return res


def load(path):
    with open(path) as f:
        keys = f.readline().strip().split(",")
        a = np.loadtxt(f, delimiter=",")
    return {k: a[:, i] for i, k in enumerate(keys)}


def centred(d, body, width):
    """[v(t + W/2) - v(t - W/2)] / W on the run's own samples, linearly interpolated."""
    t, vy = d["t"], d["d_%s_vel_y" % body]
    return (np.interp(t + width / 2, t, vy) - np.interp(t - width / 2, t, vy)) / width


def window(d, w):
    return (d["t"] >= w[0] - 1e-9) & (d["t"] <= w[1] + 1e-9)


def releases(d):
    bad = np.nonzero((d["hands"] < 2) | (d["feet"] < 2))[0]
    return float(d["t"][bad[0]]) if len(bad) else None


def metrics(d, w, ref):
    """w: the reference-configuration window of the same case, so every configuration is read over the same physical time."""
    m, k = {}, window(d, w)
    for body in ("torso", "pelvis", "chassis"):
        m[body + "_ay50_hist_peak"] = np.abs(d[body + "_ay50"][k]).max()
        for ms in (50, 100, 200):
            a = centred(d, body, ms / 1000)[k]
            m["%s_a%d_peak" % (body, ms)] = np.abs(a).max()
            m["%s_a%d_rms" % (body, ms)] = np.sqrt(np.mean(a * a))
    for key in ("hand_r_force", "hand_l_force", "peg_r_load", "peg_l_load"):
        m[key + "_peak"] = d[key][k].max()
    for side in "rl":
        m["peg_%s_vertical_min" % side] = d["peg_%s_vertical" % side][k].min()
    m["seat_vertical_peak"] = np.abs(d["seat_vertical"][k]).max()
    for j in ("lumbar", "hip_r", "knee_r", "shoulder_r", "elbow_r"):
        err = np.sqrt(sum(d["d_%s_errv_%s" % (j, c)][k] ** 2 for c in "xyz"))
        tau = np.sqrt(sum(d["d_%s_torque_%s" % (j, c)][k] ** 2 for c in "xyz"))
        req = np.sqrt(sum(d["d_%s_requested_%s" % (j, c)][k] ** 2 for c in "xyz"))
        m[j + "_err_rms"], m[j + "_torque_rms"], m[j + "_requested_rms"] = [np.sqrt(np.mean(x * x)) for x in (err, tau, req)]
    m["saturated_steps"] = float((d["saturated"][k] > 0).sum())
    m["gain_limited_steps"] = sum(float(d[c][k].sum()) for c in d if c.endswith("_gain_limited"))
    m["joint_velerr_rms"] = np.sqrt(np.mean(d["d_joint_velerr_max"][k] ** 2))
    m["hand_velerr_rms"] = np.sqrt(np.mean(d["d_handgrip_r_velerr"][k] ** 2))
    m["joint_poserr_max_mm"] = d["d_joint_poserr_max"][k].max() * 1000
    m["release_time"] = releases(d)
    # Difference from the reference run of the same case, on the reference time stamps (RMS over the common window).
    kr = window(ref, w)
    tr = ref["t"][kr]
    def diff(cols):
        return np.sqrt(np.mean(sum((np.interp(tr, d["t"], d[c]) - ref[c][kr]) ** 2 for c in cols)))
    m["diff_roll_rad"] = diff(["roll"])
    m["diff_chassis_vel"] = diff(["d_chassis_vel_%s" % c for c in "xyz"])
    m["diff_plan_accel"] = diff(["d_plan_accel_x", "d_plan_accel_z"])
    m["diff_ref_pelvis_mm"] = 1000 * diff(["d_ref_pelvis_pos_%s" % c for c in "xyz"])
    m["diff_elbow_target_rad"] = diff(["d_elbow_r_target"])
    m["diff_knee_target_rad"] = diff(["d_knee_r_target"])
    return {k_: (None if v is None else float(v)) for k_, v in m.items()}


def analyse():
    meta = {p.stem: json.loads(p.read_text()) for d in (DATA, SWEEP) for p in d.glob("*.json")}
    files = {p.stem: p for d in (DATA, SWEEP) for p in d.glob("*.csv")}
    cache, rows = {}, []
    def get(n):
        if n not in cache:
            cache[n] = load(files[n])
        return cache[n]
    offset = {}
    for n, m in sorted(meta.items()):
        v, h, a = int(m["speed"]), round(m["height"] * 1000), round(m["approach"] * 1000)
        ref_name = "v%d_ref_h%03d_a%d_normal" % (v, h, a)
        if ref_name not in meta:  # flat controls are identical for every phase
            ref_name = "v%d_ref_h%03d_a3000_normal" % (v, h)
        case_bump = "v%d_ref_h050_a%d_normal" % (v, a)
        w = meta[case_bump]["window"]  # a flat run is read over the matching bump run's window
        d, ref = get(n), get(ref_name)
        cfg, mode = n.split("_")[1], n.split("_", 4)[4]
        rows.append({"run": n, "speed": v, "config": cfg, "mode": mode, "height_mm": h, "approach_ms": a, **metrics(d, w, ref)})
        if mode == "normal" and h == 50 and a == 3000 and "sweep" not in cfg:
            k = window(d, w)
            t, hist = d["t"][k], d["torso_ay50"][k]
            dt, vy = m["dt"], d["d_torso_vel_y"]
            offset[n] = {str(s): float(np.abs((np.interp(t + s * dt + .025, d["t"], vy) - np.interp(t + s * dt - .025, d["t"], vy)) / .05 - hist).max())
                         for s in (0, -1)}
    return rows, offset, get, meta


def summarise(rows):
    """Median over the five phases per (speed, config, mode, height)."""
    groups = {}
    for r in rows:
        if "sweep" in r["config"] or (r["height_mm"] == 0 and r["approach_ms"] != 3000):
            continue
        groups.setdefault((r["speed"], r["config"], r["mode"], r["height_mm"]), []).append(r)
    out = []
    for key, g in sorted(groups.items()):
        e = dict(zip(("speed", "config", "mode", "height_mm"), key), n=len(g), released=sum(r["release_time"] is not None for r in g))
        for k in g[0]:
            if k in ("run", "speed", "config", "mode", "height_mm", "approach_ms", "release_time"):
                continue
            x = [r[k] for r in g]
            e[k], e[k + "_min"], e[k + "_max"] = float(np.median(x)), min(x), max(x)
        out.append(e)
    return out


def table(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def plots(get, meta):
    def overlay(name, runs, series, title, t0=1.5, t1=5.0):
        fig, ax = plt.subplots(len(series), 1, figsize=(12, 2.6 * len(series)), sharex=True)
        for x, (label, fn) in zip(np.atleast_1d(ax), series):
            for run, style in runs:
                d = get(run)
                x.plot(d["t"], fn(d), lw=0.8, label=style)
            x.set_ylabel(label)
            x.set_xlim(t0, t1)
            x.grid(alpha=.3)
        np.atleast_1d(ax)[0].legend(fontsize=8, ncol=4)
        np.atleast_1d(ax)[0].set_title(title)
        np.atleast_1d(ax)[-1].set_xlabel("t (s)")
        fig.tight_layout()
        fig.savefig(OUT / (name + ".png"), dpi=90)
        plt.close(fig)
    mag = lambda stem: lambda d: np.sqrt(sum(d[stem + "_" + c] ** 2 for c in "xyz"))
    for v in (5, 8):
        for h in (0, 50):
            tag = "v%d_h%03d" % (v, h)
            run = lambda cfg, mode="normal": "v%d_%s_h%03d_a3000_%s" % (v, cfg, h, mode)
            runs = [(run("ref"), "120 Hz/10"), (run("dt240"), "240 Hz/10"), (run("it40"), "120 Hz/40"), (run("dt240", "hold_all"), "240 Hz, rider 120 Hz")]
            overlay(tag + "_accel", runs, [(b + " a50 (m/s2)", (lambda b: lambda d: centred(d, b, .05))(b)) for b in ("torso", "pelvis", "chassis")], tag)
            overlay(tag + "_controller", runs, [("planner a_z", lambda d: d["d_plan_accel_z"]), ("elbow_r target (rad)", lambda d: d["d_elbow_r_target"]),
                    ("elbow_r error (rad)", mag("d_elbow_r_errv")), ("lumbar error (rad)", mag("d_lumbar_errv")),
                    ("elbow_r torque (Nm)", mag("d_elbow_r_torque")), ("lumbar torque (Nm)", mag("d_lumbar_torque"))], tag)
            overlay(tag + "_support", runs, [("hand_r (N)", lambda d: d["hand_r_force"]), ("hand_l (N)", lambda d: d["hand_l_force"]),
                    ("peg_r vertical (N)", lambda d: d["peg_r_vertical"]), ("seat vertical (N)", lambda d: d["seat_vertical"])], tag)
            replay = [(run("ref"), "10 it, closed loop"), (run("it40"), "40 it, closed loop"),
                      (run("it40", "replay_ref"), "40 it, inputs from 10"), (run("ref", "replay_it40"), "10 it, inputs from 40")]
            overlay(tag + "_replay", replay, [("torso a50", lambda d: centred(d, "torso", .05)), ("roll (rad)", lambda d: d["roll"]),
                    ("hands gripped", lambda d: d["hands"])], tag + " replay")


def body_replay(meta):
    main_window = {(int(m["speed"]), round(m["approach"] * 1000)): m["window"] for n, m in meta.items() if "_ref_h050_" in n and m["mode"] == "normal"}
    rows, control = [], {"pairs": 0, "differing": []}
    for p in sorted(BODY.glob("*.csv")):
        v, cfg, h, a, mode = p.stem.split("_", 4)
        v, h, a = int(v[1:]), int(h[1:]), int(a[1:])
        if mode == "normal":
            continue
        d = load(p)
        closed = load(DATA / ("v%d_%s_h%03d_a%d_normal.csv" % (v, cfg, h, a)))
        source = "ref" if mode.endswith("_ref") else "it40"
        if source == cfg:
            control["pairs"] += 1
            if physical(p) != physical(DATA / ("v%d_%s_h%03d_a%d_normal.csv" % (v, cfg, h, a))):
                control["differing"].append(p.stem)
            continue
        w = main_window[(v, a)]
        k = window(d, w)
        given = load(DATA / ("v%d_%s_h%03d_a%d_normal.csv" % (v, source, h, a)))
        e = {"speed": v, "world": cfg, "inputs_from": source, "height_mm": h, "approach_ms": a, "release_time": releases(d),
             "roll_diff_rms_rad": float(np.sqrt(np.mean((d["roll"] - closed["roll"])[k] ** 2)))}
        for name, x in (("replayed", d), ("closed_same_world", closed), ("closed_source", given)):
            e["torso_a50_peak_" + name] = float(np.abs(centred(x, "torso", .05)[k]).max())
            e["torso_a50_rms_" + name] = float(np.sqrt(np.mean(centred(x, "torso", .05)[k] ** 2)))
        rows.append(e)
    return rows, control


def extras(meta):
    out = {"full_replay_first_roll_diff_over_0.02rad_s": {}, "flat_torso_oscillation": {}, "pre_bump_torso_a50_rms": {}}
    for p in sorted(DATA.glob("*_h0*_a3000_replay_*.csv")):
        v, cfg, h, a, mode = p.stem.split("_", 4)
        if mode.split("_")[1] == cfg:
            continue
        d, c = load(p), load(DATA / ("%s_%s_%s_%s_normal.csv" % (v, cfg, h, a)))
        x = np.interp(c["t"], d["t"], d["roll"])
        bad = np.nonzero(np.abs(x - c["roll"]) > 0.02)[0]
        out["full_replay_first_roll_diff_over_0.02rad_s"][p.stem] = float(c["t"][bad[0]]) if len(bad) else None
    for p in sorted(list(DATA.glob("*_h000_a3000_normal.csv")) + list(SWEEP.glob("*_h000_a3000_normal.csv"))):
        d = load(p)
        k = window(d, [1.5, 5.0])
        a = centred(d, "torso", .05)[k]
        dt = meta[p.stem]["dt"]
        spec = np.abs(np.fft.rfft((a - a.mean()) * np.hanning(len(a))))
        f = np.fft.rfftfreq(len(a), dt)
        out["flat_torso_oscillation"][p.stem] = {"rms": float(a.std()), "dominant_hz": float(f[1:][spec[1:].argmax()])}
    for p in sorted(DATA.glob("*_h050_a3000_normal.csv")):
        d = load(p)
        t0 = meta[p.stem.replace(p.stem.split("_")[1], "ref")]["window"][0]
        out["pre_bump_torso_a50_rms"][p.stem] = float(np.sqrt(np.mean(centred(d, "torso", .05)[window(d, [t0 - 1.0, t0])] ** 2)))
    return out


def main():
    v = verify()
    (OUT / "verification.json").write_text(json.dumps(v, indent=1))
    rows, offset, get, meta = analyse()
    table(OUT / "per_run.csv", rows)
    table(OUT / "summary.csv", summarise(rows))
    (OUT / "ay50_offset.json").write_text(json.dumps(offset, indent=1))
    plots(get, meta)
    br, control = body_replay(meta)
    table(OUT / "body_replay.csv", br)
    x = extras(meta)
    x["body_replay_identity_control"] = control
    (OUT / "extras.json").write_text(json.dumps(x, indent=1))
    sweep_plot()


def sweep_plot():
    rows = list(csv.DictReader(open(OUT / "per_run.csv")))
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.8))
    for v, mark in ((5, "o-"), (8, "s-")):
        pts = {}
        for r in rows:
            if int(r["speed"]) == v and r["height_mm"] == "50" and r["approach_ms"] == "3000" and r["mode"] == "normal":
                c = r["config"]
                it = 10 if c in ("ref", "dt240") else 40 if c == "it40" else int(c.split("-")[1])
                if c == "dt240" or c.startswith("sweep240"):
                    continue
                pts[it] = r
        its = sorted(pts)
        for x, (key, label) in zip(ax, (("torso_ay50_hist_peak", "torso ay50 peak"), ("joint_velerr_rms", "joint anchor velocity residual (m/s)"),
                                      ("elbow_r_torque_rms", "elbow_r torque RMS (Nm)"))):
            x.semilogx(its, [float(pts[i][key]) for i in its], mark, label="%d m/s" % v)
            x.set_title(label)
            x.set_xlabel("solver iterations (dt 1/120)")
    ax[0].legend()
    fig.tight_layout()
    fig.savefig(OUT / "sweep_convergence.png", dpi=90)
    plt.close(fig)

main()
