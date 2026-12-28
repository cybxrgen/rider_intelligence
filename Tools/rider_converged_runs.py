#!/usr/bin/env python3
"""Stage 3B-b.2 run definitions and runner. Uses Tools/rider_sensitivity_probe.gd unchanged, one Godot process per run.
  python3 Tools/rider_converged_runs.py <work_dir> [--extension] [--budget SECONDS]      (run from the repository root)
Needs GODOT=<binary>. Finished runs are skipped, so it can be repeated until it prints ALL DONE."""
import hashlib, json, lzma, os, pathlib, subprocess, sys, time

SPEEDS = (5, 8)
PHASES = (2.90, 2.95, 3.00, 3.05, 3.10)
FLAT_APPROACHES = (3.00, 2.90)  # both, to prove a flat run does not depend on the obstacle position
PRIMARY = ((120, 160), (240, 160))
LADDER = ((120, 240), (240, 80), (240, 240))  # nominal phase; the other levels are reused from Stage 3B-b.1
EXTENSION = ((120, 320), (240, 320))


def job(speed, hz, iterations, height, approach):
    return {"id": "v%d_i%d-%d_h%03d_a%d" % (speed, hz, iterations, round(height * 1000), round(approach * 1000)), "speed": speed,
            "height": height, "dt": 1.0 / hz, "iterations": iterations, "approach": approach, "mode": "normal"}


def jobs(extension=False):
    out = []
    for v in SPEEDS:
        if extension:
            out += [job(v, hz, it, h, 3.00) for hz, it in EXTENSION for h in (0.0, 0.05)]
            continue
        out += [job(v, hz, it, h, 3.00) for hz, it in LADDER for h in (0.0, 0.05)]
        for hz, it in PRIMARY:
            out += [job(v, hz, it, 0.0, a) for a in FLAT_APPROACHES]
            out += [job(v, hz, it, 0.05, a) for a in PHASES]
    return out


def estimate(j):
    return 5 + 5.5 / j["dt"] * (0.012 + 0.0004 * j["iterations"])


OUT = pathlib.Path("Tests/converged_baseline_b2")
# Stage 3B-b.1 nominal-phase sweep levels reused here (B1 committed their checksums but not their data).
REUSED = [(120, 5), (120, 20), (120, 80), (240, 40)]


def pack(work, sweep):
    """Compress new and reused runs into the repository, with checksums of the uncompressed CSVs and every run's metadata."""
    raw = OUT / "raw"
    raw.mkdir(parents=True, exist_ok=True)
    b1 = {l.split()[1]: l.split()[0] for l in pathlib.Path("Tests/sensitivity_b1/raw_sha256.txt").read_text().splitlines()}
    found = [(p, "new") for p in sorted((work / "data").glob("*.csv"))]
    for v in SPEEDS:
        for hz, it in REUSED:
            for h in (0, 50):
                p = sweep / ("v%d_sweep%d-%d_h%03d_a3000_normal.csv" % (v, hz, it, h))
                if hashlib.sha256(p.read_bytes()).hexdigest() != b1["sweep/" + p.name]:
                    sys.exit("reused file does not match the Stage 3B-b.1 checksum: %s" % p)
                found.append((p, "reused from Stage 3B-b.1"))
    sums, runs = [], {}
    for p, origin in found:
        data = p.read_bytes()
        meta = json.loads(p.with_suffix(".json").read_text())
        wall = p.with_name(p.stem + ".wall.json")
        if wall.exists():
            meta.update(json.loads(wall.read_text()))
        meta["origin"] = origin
        sums.append("%s  %s\n" % (hashlib.sha256(data).hexdigest(), p.name))
        runs[p.stem] = meta
        (raw / (p.name + ".xz")).write_bytes(lzma.compress(data, preset=9))
    (OUT / "raw_sha256.txt").write_text("".join(sums))
    (OUT / "manifest.json").write_text(json.dumps({"base_commit": "1dc57e04060dc122e0373940737a34e165f4bc86",
        "engine": "Godot 4.7.2.stable.official.ed1daf0bf, linux x86_64, one CPU core", "criteria_sha256":
        hashlib.sha256((OUT / "criteria.json").read_bytes()).hexdigest(), "runs": runs}, indent=1))
    print("packed", len(found))


def main():
    work = pathlib.Path(sys.argv[1])
    if "--pack" in sys.argv:
        pack(work, pathlib.Path(sys.argv[sys.argv.index("--pack") + 1]))
        return
    extension = "--extension" in sys.argv
    budget = float(sys.argv[sys.argv.index("--budget") + 1]) if "--budget" in sys.argv else 1e9
    data = work / "data"
    data.mkdir(parents=True, exist_ok=True)
    start = time.time()
    todo = [j for j in jobs(extension) if not (data / (j["id"] + ".wall.json")).exists()]
    for n, j in enumerate(todo):
        if n and time.time() - start + estimate(j) > budget:
            print("remaining", len(todo) - n)
            return
        path = work / "job.json"
        path.write_text(json.dumps([j]))
        t = time.time()
        r = subprocess.run([os.environ["GODOT"], "--headless", "--path", ".", "--script", "res://Tools/rider_sensitivity_probe.gd",
                            "--", "--out=%s" % data, "--jobs=%s" % path], capture_output=True, text=True)
        if r.returncode or "SCRIPT ERROR" in r.stdout + r.stderr or not (data / (j["id"] + ".json")).exists():
            sys.exit("FAILED %s rc=%d\n%s" % (j["id"], r.returncode, (r.stdout + r.stderr)[-2000:]))
        wall = time.time() - t
        (data / (j["id"] + ".wall.json")).write_text(json.dumps({"wall_seconds": wall, "includes": "engine start, logging and CSV writing"}))
        print(j["id"], "%.0f s" % wall, flush=True)
    print("ALL DONE")


if __name__ == "__main__":
    main()
