#!/usr/bin/env bash
# Regenerates every Stage 3B-b.1 run and the analysis. Run from the repository root (about 50 minutes, about 700 MB).
# Usage: GODOT=<Godot 4.7.2 binary> Tools/rider_sensitivity_run.sh <work_dir>
set -euo pipefail
work="$1"
python3 Tools/rider_sensitivity_jobs.py "$work/jobs"
for jobs in "$work"/jobs/{main,sweep,body}_*.json; do
	name="$(basename "$jobs" .json)"
	case "$name" in main_*) dir=data ;; sweep_*) dir=sweep ;; *) dir=body ;; esac
	"$GODOT" --headless --path . --script res://Tools/rider_sensitivity_probe.gd -- --out="$work/$dir" --jobs="$jobs"
done
(cd "$work" && find data sweep body -name '*.csv' | LC_ALL=C sort | xargs sha256sum > raw_sha256.txt)
python3 Tools/rider_sensitivity_analyze.py "$work/data" "$work/sweep" "$work/body" "$work/out"
