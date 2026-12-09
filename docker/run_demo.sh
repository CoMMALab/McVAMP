#!/usr/bin/env bash
# McVAMP replication demo (headless, CPU only). Runs the paper's benchmarks and the OMPL baselines on the
# shared problems, summarises them, and prints "[demo] RESULT: PASS|FAIL".
#
# Env: FULL=1      run all 1000 plane / 766 line problems (default: first LP_LIMIT=200 of each)
#      OMPL_TIME=S time budget of each OMPL run (default 60 s; the paper used 100 s for the maze)
#      TRIALS=N    repetitions of the --quick McVAMP runs (default 5)
set -u
BIN=/mcvamp/build/experiments/bin
OUT=${OUT:-/tmp/demo}
mkdir -p "$OUT"
LP_LIMIT=${LP_LIMIT:-200}
[ "${FULL:-0}" = "1" ] && LP_LIMIT=100000
OMPL_TIME=${OMPL_TIME:-60}
TRIALS=${TRIALS:-5}
fail=0

echo "[demo] CPU: $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2)  avx2=$(grep -c -m1 avx2 /proc/cpuinfo)"
echo "[demo] load: $(cat /proc/loadavg)"

summ() { # summarise a study's Final Result block: planning_ms stats and on_manifold
python3 - "$1" <<'EOF'
import sys, statistics as st
lines = open(sys.argv[1]).read().splitlines()
try:
    i = next(k for k, l in enumerate(lines) if l.startswith('------Final Result'))
except StopIteration:
    print("  no Final Result block"); sys.exit(1)
hdr = [h.strip() for h in lines[i+1].lstrip('# ').split(',')]
ms, onm = [], []
for l in lines[i+2:]:
    if l.startswith('---'): break
    v = [x.strip() for x in l.split(',')]
    ms.append(float(v[hdr.index('planning_ms')])); onm.append(int(v[hdr.index('on_manifold')]))
solved = [l for l in lines if l.startswith('Solved ')]
if not ms:
    print("  solved 0"); sys.exit(1)
print(f"  {solved[-1] if solved else ''}; planning ms: median {st.median(ms):.3f}, mean {st.mean(ms):.3f}, "
      f"min {min(ms):.3f}, max {max(ms):.3f}; on_manifold all: {all(onm)}")
sys.exit(0 if all(onm) else 1)
EOF
}

run() { # name, logfile, command...
    local name=$1 log=$2; shift 2
    echo; echo "[demo] === $name: ${*#$BIN/} ==="
    local t0=$(date +%s.%N)
    "$@" > "$log" 2>&1; local rc=$?
    echo "[demo] $name exit=$rc wall=$(python3 -c "print(round($(date +%s.%N)-$t0,1))") s"
    return $rc
}

# 1. Maze benchmark (paper Table I, McVAMP row): 100 problems, pen attached, plane + yaw-free constraint.
run benchmark_maze $OUT/maze.log $BIN/benchmark_maze --results=$OUT/maze.json
grep -A6 -- '------ Summary' $OUT/maze.log
python3 - $OUT/maze.json <<'EOF' || fail=1
import sys, json, statistics as st
r = json.load(open(sys.argv[1]))
key = next(k for k in r[0] if 'time' in k)
t = sorted(x[key] / 1e9 for x in r if x['success'])
q = lambda p: t[min(len(t) - 1, int(p * len(t)))]
print(f"[demo] maze: solved {len(t)}/{len(r)}; seconds mean {st.mean(t):.4f} Q1 {q(.25):.4f} median {st.median(t):.4f} Q3 {q(.75):.4f} 95% {q(.95):.4f}")
print("[demo] paper Table I McVAMP: mean 0.032 Q1 0.002 median 0.006 Q3 0.014 95% 0.058 succ 82%")
sys.exit(0 if len(t) >= 70 else 1)
EOF

# 2. Line / plane benchmarks (paper Fig. 5, position-only variants LP / PP).
for set in line plane; do
    run benchmark_$set $OUT/$set.log $BIN/benchmark_line_plane --problems=$set --limit=$LP_LIMIT
    grep -A6 -- '------ Summary' $OUT/$set.log
    python3 - $OUT/$set.log $set <<'EOF' || fail=1
import sys, re, statistics as st
txt = open(sys.argv[1]).read()
t = [float(x) for x in re.findall(r'solved in ([0-9.e+-]+) ms', txt)]
n = len(re.findall(r'^problem \d+', txt, re.M))
print(f"[demo] {sys.argv[2]}: solved {len(t)}/{n}; median {st.median(t):.3f} ms, mean {st.mean(t):.3f} ms, max {max(t):.3f} ms")
sys.exit(0 if len(t) >= 0.95 * n else 1)
EOF
done

# 3. McVAMP vs OMPL on the same single problems.
run crrtc_maze_quick $OUT/crrtc_maze.log $BIN/crrtc_maze --quick --trials=$TRIALS --output=$OUT/maze_traj.txt
summ $OUT/crrtc_maze.log || fail=1
run ompl_statespace_maze $OUT/ompl_maze.log $BIN/ompl_constrained_statespace --scene=maze --time=$OMPL_TIME --output=$OUT/ompl_maze.txt
tail -2 $OUT/ompl_maze.log

run crrtc_spheres_quick $OUT/crrtc_spheres.log $BIN/crrtc_spheres --quick --trials=$TRIALS --output=$OUT/spheres.txt
summ $OUT/crrtc_spheres.log || fail=1
run ompl_statespace_cage $OUT/ompl_cage.log $BIN/ompl_constrained_statespace --scene=cage --time=$OMPL_TIME --output=$OUT/ompl_cage.txt
tail -2 $OUT/ompl_cage.log
run ompl_constrained_projected $OUT/ompl_proj.log $BIN/ompl_constrained_projected --output=$OUT/ompl_proj.txt
tail -2 $OUT/ompl_proj.log
run ompl_pinocchio $OUT/ompl_pin.log $BIN/ompl_pinocchio --time=$OMPL_TIME --output=$OUT/ompl_pin.txt
tail -2 $OUT/ompl_pin.log

# 4. Higher-dimensional constraint stacks (paper Sec. V-B / V-C): bimanual iiwa, Digit box transport.
run iiwa_bimanual_quick $OUT/iiwa.log $BIN/iiwa_bimanual_planning --quick --trials=$TRIALS --output=$OUT/iiwa.txt
summ $OUT/iiwa.log || fail=1
run digit_transport_quick $OUT/digit.log $BIN/digit_transport --quick --trials=$TRIALS --output=$OUT/digit.txt
summ $OUT/digit.log || fail=1

echo; echo "[demo] load at end: $(cat /proc/loadavg)"
if [ $fail = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $fail
