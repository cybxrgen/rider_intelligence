#!/usr/bin/env bash
# Reproduces every case reported from Tools/rider_ripple_probe.gd. Run from the repository root.
# Usage: GODOT=<Godot 4.7.2> bash Tests/ripple_probe_results/run.sh <set>   with set one of: lean ablation gain5 gain8 bump
set -euo pipefail
dir=Tests/ripple_probe_results
probe() { "$GODOT" --headless --path . --script res://Tools/rider_ripple_probe.gd -- "$@" 2>/dev/null | grep -v "^Godot Engine" | sed '/^$/d'; }
GAIN="gain_1:0:gain_1:10,gain_2:0:gain_2:10,gain_3:0:gain_3:10,gain_4:0:gain_4:10,gain_4_40it:0:gain_4:40,one_hand:0:one_hand:10,freeze_body:0:freeze_body:10,lean_0.6:0.6:none:10"
BUMP="gain4_10it:0:gain_4:10,gain1_10it:0:gain_1:10,gain4_40it:0:gain_4:40,gain1_40it:0:gain_1:40"
case "$1" in
	lean) probe --speed=5 --cases=straight:0:none:10,steer_0.05:0.05:none:10,steer_0.15:0.15:none:10,steer_0.3:0.3:none:10,steer_0.6:0.6:none:10,straight_40it:0:none:40,lean_40it:0.3:none:40 > $dir/lean_5ms.txt ;;
	ablation) probe --speed=5 --cases=freeze_all:0:freeze_all:10,freeze_arms:0:freeze_arms:10,freeze_body:0:freeze_body:10,no_hands:0:no_hands:10,no_feet:0:no_feet:10,elbow_offset:0:elbow_offset:10,lumbar_pitch:0:lumbar_pitch:10,lumbar_roll:0:lumbar_roll:10,no_bar_damping:0:no_bar_damping:10,unit_bar_gain:0:unit_bar_gain:10,no_bar_feedback:0:no_bar_feedback:10,compliant_arms:0:compliant_arms:10,one_hand:0:one_hand:10 > $dir/ablation_5ms.txt ;;
	gain5) probe --speed=5 --cases=$GAIN > $dir/gain_5ms.txt ;;
	gain8) probe --speed=8 --cases=$GAIN > $dir/gain_8ms.txt ;;
	bump) for v in 5 8; do probe --speed=$v --height=0.05 --cases=$BUMP > $dir/bump_${v}ms.txt; done ;;
esac
