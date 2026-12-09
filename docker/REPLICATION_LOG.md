---
venue: IROS
year: 2026
repo: CoMMALab__McVAMP
url: https://github.com/CoMMALab/McVAMP
commit: 17db19f
paper: Vectorizing Projection in Manifold-Constrained Motion Planning for Real-Time Whole-Body Control
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh
base_image: ubuntu:24.04
gpu_required: "no"
data: bundled (maze/line/plane benchmark problem JSONs, shelves; vamp submodule cloned at pinned commit 6b454dc)
demo: maze benchmark (100 problems), line/plane benchmarks, McVAMP vs OMPL (compiled projection and pinocchio) on the shared maze and sphere-cage problems, bimanual iiwa and Digit whole-body quick runs
run_command: docker build --progress=plain -t osrr/commalab__mcvamp:demo . && docker run --rm --name osrr_mcvamp osrr/commalab__mcvamp:demo
result: success
result_detail: maze 79/100 solved, median 7.3 ms (paper 82%, 6 ms); line 762/766, plane 1000/1000 (median 0.15/0.47 ms); maze problem McVAMP 57 ms vs OMPL(comp.) 10-32 s; cage McVAMP 0.9 ms vs OMPL+pinocchio 7.6-14 s; iiwa 11 ms, Digit 103 ms, all on-manifold
fixes: submodules are SSH URLs -> clone vamp over https at pinned commit; OMPL 1.7.0 built from source (stock virtual Constraint::project(State*) replaces the unpublished OMPL fork); robotpkg pinocchio 4.1 lacks spatial/log.hpp and segfaults when linked into AVX2 code (ABI/alignment) -> pinocchio 3.4.0 built from source with the same -march; VAMP_ARCH pinned to x86-64-v3
image_size: 1.05 GB
build_minutes: 10
work_minutes: 55
date: "2026-12-06"
---

## Summary

McVAMP (CPU SIMD manifold-constrained RRT-Connect built on VAMP) builds and runs fully CPU-only in Docker
(the GPU is only used by the paper's cuRobo baseline, which is not in the repository). The default container
runs the paper's maze benchmark (Table I), the line/plane benchmarks (Fig. 5), McVAMP vs. the OMPL
baselines on the same problems, and the bimanual iiwa (Table II setting) and Digit whole-body (Sec. V-C)
examples, and ends with `[demo] RESULT: PASS`. The success rates match the paper and
the authors' README, and the times are close to them. On the same problems McVAMP is 2-4 orders of magnitude faster than OMPL.

## Repository

- `vamp/` (submodule, CoMMALab/vamp `stack-4-mcvamp`, pinned 6b454dc): header-only planner, constraint
  projection (InnerLM/OuterLM/GradDesc), generated robot headers (panda, bimanual_panda, digit, g1_unitree,
  bimanual_iiwa, ...). `cricket/` (submodule): URDF -> header code generator (not needed; headers already in vamp).
- `experiments/`: CMake project with C++ studies/benchmarks (`cpp/`), Python scripts, assets.
- Host CPU: i7-11700KF (AVX2, AVX-512, FMA); paper: i7-13700K at 5.4 GHz.

## Steps

1. Submodules not checked out and declared with `git@github.com:` URLs. vamp at 6b454dc is public over https;
   the Dockerfile clones it (repo left untouched).
2. Dockerfile on ubuntu:24.04: apt Eigen 3.4/Boost/nlohmann-json; OMPL 1.7.0 from source. The README asks for
   a "vamp fork of OMPL" with a virtual `Constraint::project(State*)`; stock OMPL 1.7.0 already declares it
   virtual, so stock works. `VAMP_ARCH="-march=x86-64-v3 -mavx2"` instead of `-march=native`. Built 12 targets
   (no g1_* to save time) with -j3.
3. First pinocchio attempt: robotpkg `robotpkg-pinocchio` 4.1.0.
   - `ompl_pinocchio.cc:51: fatal error: pinocchio/spatial/log.hpp: No such file or directory` (header moved in
     pinocchio 4); worked around with a shim header.
   - Then `ompl_pinocchio` segfaulted (`vmovapd` in `ModelTpl::operator=`; with `EIGEN_MAX_ALIGN_BYTES=16`
     it crashed in `~ModelTpl`). A minimal test (load panda URDF, copy Model) works with baseline flags and
     segfaults with `-march=x86-64-v3`. The prebuilt library's ABI does not match AVX2 code, and vamp requires AVX2.
   - Fix: drop robotpkg and the shim, build pinocchio v3.4.0 from source with the same `-march`
     (no python, no collision, no template instantiation; ~2.5 min).
4. First demo run: the maze results file is a JSON array, not JSON lines, so the parser was fixed. Second run: PASS.
5. Extra run: full line (766) and plane (1000) sets, and 3 more OMPL maze (100 s budget) and pinocchio runs.

## Result

Demo run (`docker run --rm osrr/commalab__mcvamp:demo`), host load average 3-5 on 16 threads
(other replications running in parallel), wall time about 2.3 min:

```
[demo] maze: solved 79/100; seconds mean 0.0617 Q1 0.0034 median 0.0073 Q3 0.0189 95% 0.4751
[demo] paper Table I McVAMP: mean 0.032 Q1 0.002 median 0.006 Q3 0.014 95% 0.058 succ 82%
[demo] line: solved 200/200; median 0.130 ms, mean 1.220 ms, max 61.793 ms
[demo] plane: solved 200/200; median 0.078 ms, mean 0.183 ms, max 2.490 ms
crrtc_maze --quick (5 trials): planning ms median 57.006; on_manifold all: True
ompl_constrained_statespace --scene=maze: Found solution in 31516.7 ms
crrtc_spheres --quick (5 trials): planning ms median 0.913; on_manifold all: True
ompl_constrained_statespace --scene=cage: Found solution in 12699.6 ms
ompl_constrained_projected (OMPL RRTC + vamp projection/edge validation): Found solution in 419.292 ms
ompl_pinocchio (cage/line problem, constraint via pinocchio): Found solution in 8644.46 ms
iiwa_bimanual_planning --quick: planning ms median 11.195 (min 3.97, max 30.9); on_manifold all: True
digit_transport --quick: planning ms median 102.772; on_manifold all: True
[demo] RESULT: PASS
```

Extra run (load about 4): full line set 762/766 solved (99.5%), median 0.153 ms; full plane set 1000/1000,
median 0.469 ms. OMPL (compiled projection) on the maze problem: 19.2, 10.2, 7.7 s (plus 31.5 and 13.0 s
in earlier runs). OMPL + pinocchio on the cage problem: 7.6, 14.1, 11.4 s (plus 8.6 s).

Comparison with the paper:

| | paper | this replication |
|---|---|---|
| Maze (100 problems), McVAMP success | 82% (README: 79/100 on this tree) | 79/100 |
| Maze McVAMP median / mean / 95% | 6 ms / 32 ms / 58 ms | 7.3 ms / 62 ms / 475 ms |
| Maze OMPL (comp.) / OMPL mean | 13.25 s / 25.10 s (100 problems) | single maze problem: 7.7-31.5 s (OMPL comp.) vs McVAMP 57 ms on that problem |
| Line / plane (README medians) | 0.11 ms / 0.34 ms, 758/766, 1000/1000 | 0.15 ms / 0.47 ms, 762/766, 1000/1000 |
| Bimanual iiwa (Table II) | 1.4-3.5 ms mean per leg | 4-31 ms for the shipped single start/goal (--quick defaults, not the tuned per-leg setting) |
| Digit planning (Table III) | 5-16 ms (Core Ultra 7, tuned) | 103 ms for digit_transport --quick in the shelf |

Success rates match the paper and the README. Median times are within 1.2-1.4x on a slower, loaded CPU.
The maze mean and 95th percentile are higher, driven by a few slow problems. The speed-up over OMPL on the same
problem is 2-4 orders of magnitude (maze ~200-550x over OMPL with McVAMP's compiled projection; cage ~10^4x over
OMPL with pinocchio), which supports the paper's "100-2000x" claim.

## How to reproduce

```bash
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/CoMMALab__McVAMP.git
cd CoMMALab__McVAMP
docker build --progress=plain -t osrr/commalab__mcvamp:demo .
docker run --rm --name osrr_mcvamp osrr/commalab__mcvamp:demo                # ~2-3 min, RESULT line at the end
docker run --rm --name osrr_mcvamp -e FULL=1 -e OMPL_TIME=100 osrr/commalab__mcvamp:demo
docker run --rm osrr/commalab__mcvamp:demo crrtc_spheres                     # full 960-attempt ablation grid
```

## Limitations / notes

- The OMPL baselines in the repo are single fixed problems (the maze start/goal of `crrtc_maze`, the sphere cage
  of `crrtc_spheres`), not the 100-problem maze set of Table I. The 100-problem OMPL numbers were therefore not
  reproduced; the comparison above is per problem with a few OMPL seeds. `ompl_pinocchio` only does the cage/line
  problem, not the maze.
- The cuRobo baseline (Fig. 5) and the IK-BiRRT / IK-GCS baselines (Table II) are not in the repository and were not run.
  The CDF plots of Fig. 5 (per-obstacle bins, orientation-constrained LPO/PPO variants) were not regenerated.
- The `panda_marker` maze variant is not in the tree; the maze benchmark uses the pen attachment, as the README states.
- Studies with `--trials` use a fresh Halton sampler per trial, so repeated trials give the same path; the time
  spread there is only timing noise.
- g1_* examples and the Python bindings were not built (to save build time); the headers are present, so they
  can be added to the target list.
- Timing affected by parallel host load (load average 3-15 during runs; numbers above at about 3-5). The paper's
  real-robot Digit experiments (tracking error) are hardware-only.
- vamp is built for x86-64-v3 (AVX2); the AVX-512 on this host is not used (vamp targets AVX2/NEON).
