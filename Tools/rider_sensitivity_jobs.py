#!/usr/bin/env python3
"""Writes the Stage 3B-b.1 job lists for Tools/rider_sensitivity_probe.gd, one file per batch. Usage: <dir>"""
import json, sys, pathlib

DT120, DT240 = 1.0 / 120.0, 1.0 / 240.0
CONFIGS = {"ref": (DT120, 10), "dt240": (DT240, 10), "it40": (DT120, 40)}
PHASES = [2.90, 2.95, 3.00, 3.05, 3.10]
# flat runs at two nominal toe positions: they must be identical before one is reused for every phase
CASES = [(0.0, 3.00), (0.0, 2.90)] + [(0.05, a) for a in PHASES]


def job(speed, cfg, height, approach, mode="normal", tape=None, tag=None):
    dt, it = CONFIGS[cfg]
    ident = "v%d_%s_h%03d_a%d_%s" % (speed, cfg, round(height * 1000), round(approach * 1000), tag or mode)
    j = dict(id=ident, speed=speed, height=height, dt=dt, iterations=it, approach=approach, mode=mode)
    if tape:
        j["tape"] = tape
    return j


out = pathlib.Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
for v in (5, 8):
    for height, a in CASES:
        name = "v%d_h%03d_a%d" % (v, round(height * 1000), round(a * 1000))
        primary = [job(v, c, height, a) for c in CONFIGS]
        hold = [job(v, "dt240", height, a, m) for m in ("hold_ref", "hold_all")]
        # replay: recorded targets and gains into the same config (bit-identity control), the other iteration count and timestep
        replay = [job(v, "ref", height, a, "replay", primary[0]["id"], "replay_ref"),
                  job(v, "it40", height, a, "replay", primary[0]["id"], "replay_ref"),
                  job(v, "dt240", height, a, "replay", primary[0]["id"], "replay_ref"),
                  job(v, "ref", height, a, "replay", primary[2]["id"], "replay_it40"),
                  job(v, "it40", height, a, "replay", primary[2]["id"], "replay_it40")]
        body = [primary[0], primary[2], job(v, "ref", height, a, "replay_body", primary[0]["id"], "bodyreplay_ref"),
                job(v, "it40", height, a, "replay_body", primary[0]["id"], "bodyreplay_ref"),
                job(v, "ref", height, a, "replay_body", primary[2]["id"], "bodyreplay_it40")]
        if not (height == 0.0 and a != 3.00):
            (out / ("body_%s.json" % name)).write_text(json.dumps(body, indent=1))
        (out / ("main_%s.json" % name)).write_text(json.dumps(primary + hold + replay, indent=1))
    # convergence sweep on the existing solver settings, nominal phase only
    sweep = []
    for height in (0.0, 0.05):
        for dt, hz, its in ((DT120, 120, (5, 20, 80, 160)), (DT240, 240, (40,))):
            for it in its:
                sweep.append(dict(id="v%d_sweep%d-%d_h%03d_a3000_normal" % (v, hz, it, round(height * 1000)), speed=v, height=height,
                                  dt=dt, iterations=it, approach=3.0, mode="normal"))
    (out / ("sweep_v%d.json" % v)).write_text(json.dumps(sweep, indent=1))
