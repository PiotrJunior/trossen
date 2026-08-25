#!/bin/sh
# Regenerates the reference vectors the Python port is checked against.
#
# Compiles iLeader/LeaderMath.swift -- the app's own source, not a copy -- so
# the fixture cannot drift from what the app computes. Rerun after any change
# to that file: a diff in the output IS a change in wire behaviour.
#
# The fixture is consumed by the teleoperator package's tests and is committed
# there, on its own branch. Pass an output path to write it directly:
#
#   tools/golden/run.sh ../trossen-teleop/packages/.../golden_leader_motion.csv
set -eu
cd "$(dirname "$0")"
OUT="${1:-golden_leader_motion.csv}"
swiftc -O -o /tmp/ileader_golden main.swift reference.swift ../../iLeader/LeaderMath.swift
/tmp/ileader_golden > "$OUT"
echo "wrote $(($(wc -l < "$OUT") - 1)) cases to $OUT"
