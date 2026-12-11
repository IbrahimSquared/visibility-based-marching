---
venue: RAL
year: 2024
repo: IbrahimSquared__visibility-based-marching
url: https://github.com/IbrahimSquared/visibility-based-marching
commit: bc5b400
paper: "Exact Wavefront Propagation for Globally Optimal One-to-All Path Planning on 2D Cartesian Grids"
languages: C++20 (solver), MATLAB/Octave (interface, bundled MSFM MEX)
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/experiments.py, docker/vbm_probe.cpp, docker/anya_vg.cpp, docker/msfm_run.m, docker/patch_msfm2d.sh, docker/octave_headless/waitfor.m, docker/octave_headless/run_interface.m
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled (images/*.png) + downloaded Moving AI sc1-map.zip (1.2 MB, AcrosstheCape.map) at build time
demo: ctest; stock ./vbm on a random 1000x1000 map and on lab_image_edited.png; upstream interface_octave.m headless; experiments on free-space exactness, a Table I analogue on AcrosstheCape against an exact any-angle ground truth plus MSFM, bundled maps against the exact ground truth, and run time vs grid size
run_command: docker build --progress=plain -t osrr/ibrahimsquared__visibility-based-marching:demo . && docker run --rm --cpus=3 --name osrr_vbm osrr/ibrahimsquared__visibility-based-marching:demo
result: success
result_detail: "VBM exact in free space (max err 5.7e-14 vs MSFM 0.19-1.86 px); AcrosstheCape 12 paths +0.166% vs exact any-angle (paper +0.360% vs Anya), Anya-compatible -0.291% (paper -0.174%), MSFM 0.37-1.90% (paper 0.925%); bundled maps +0.09-0.69%; run time linear 0.14-0.16 us/cell, R^2 0.991-0.999 (paper 0.298 us/cell, R^2 0.998) at load ~11; PASS"
fixes: Ubuntu octave 8.4 cannot render headless figures (ft_text_renderer) so based on gnuoctave/octave:9.4.0 + pkg image; bundled msfm2d.c passes 64-bit mwSize dims as int* (Octave result all -1), patched copy; MATLAB mex.h shipped next to msfm2d.c shadows Octave's, compiled from a copy; interface_octave.m textscan breaks on config comments and spaces under Octave, so a stripped config is used; waitfor() shim for headless; Anya (Java) replaced by own exact visibility-graph ground truth
image_size: 4.52 GB
build_minutes: 4
work_minutes: 60
date: "2026-12-06"
---

## Summary

Visibility-based Marching (VBM) builds cleanly with CMake (C++20, SFML 2.6) and runs
headless and CPU-only. The default container runs in about 70 s. It runs the upstream unit test, the stock
`./vbm` program (VBM, V*, A* and the distance function) on two maps, and the upstream
`interface_octave.m` (8 figures saved as PNG). It then runs experiments that reproduce the
paper's claims and ends with `[demo] RESULT: PASS`.

- **Exact in free space.** On an empty 501x501 grid the VBM distances match the analytic Euclidean
  distance to 5.7e-14. The bundled MSFM has a max error of 1.86 px (1st order),
  0.33 px (2nd order) and 0.19 px (2nd order + cross).
- **Table I analogue.** The map is Moving AI "AcrosstheCape" (768x768) with 12 paths. The
  ground truth is an exact any-angle shortest path in Anya's model. VBM is +0.166% from it,
  and longer on every path (paper: +0.360% vs Anya). VBM Anya-compatible is -0.291%
  (paper -0.174%). MSFM is +1.904% / +0.691% / +0.365% for 1st order / 2nd order /
  2nd order + cross (paper: MSFM +0.925%). VBM took 64 ms and MSFM 276-397 ms (paper:
  0.195 s and 0.268 s).
- **O(n).** On empty grids from 100² to 2000² cells the run time is linear: 0.14-0.16 µs/cell,
  R² 0.991-0.999, log-log exponent 1.10-1.11 (paper: 0.298 µs/cell on an i7-9750H, R² 0.998).
  The host load average was about 11 during these runs.

## Repository

- `src/` + `include/`: VBM solver (`visibilityBasedSolver`), V* (greedy VBM), A*, ESDF
  (`computeDistanceFunction`), config parser and environment (random rectangle maps or
  images). The solver uses a compact visibility cache (`include/solver/visibility_cache.hpp`).
- `tests/`: a ctest unit test for the cache, plus a comparison script against an older
  hash-table commit.
- `interface_octave.m` / `interface_MATLAB.m`: run `./vbm` and plot `output/*.txt`.
- `fast_marching/`: D. Kroon's MSFM (MATLAB MEX sources and Windows binaries), used as a baseline.
  `expfig/`: export_fig.
- `images/`: maze_1, maze_2, huge_maze and lab_image_edited maps. AcrosstheCape (the paper's
  Table I map) is not bundled, and neither are Anya or SR-WMM.
- No ROS, no neural networks, no Dockerfile.

## Steps

1. Read the README, the CMake file, the solver and the interface. Fetched the paper (arXiv 2409.11545)
   for the numbers. Table I: AcrosstheCape, 12 paths, VBM +0.360% / Anya-compatible
   -0.174% / MSFM +0.925% / SR-WMM +1.088% vs Anya. Scaling: 0.298 µs/cell, R² 0.998 on
   empty grids from 100² to 2000².
2. Wrote a Dockerfile on `ubuntu:24.04`. `liboctave-dev` does not exist on noble
   (`E: Unable to locate package`), so I switched to `octave-dev`.
3. `mkoctfile --mex msfm2d.c` failed: `mex.h:43:10: fatal error: matrix.h`. The repo ships
   MATLAB's `mex.h` next to the source, so the build now compiles from a copy in `/opt/msfm`.
4. MSFM then returned `-1` everywhere except the seed. In `msfm2d.c` the image size is
   `mwSize dims[2]` (64-bit in Octave) but it is passed to helpers that take `int *dims`.
   `docker/patch_msfm2d.sh` patches the copy (`int dims[2]` plus a separate `mwSize dimsm[2]`
   for `mxCreateNumericArray`). Afterwards MSFM gives sensible values (5x5 test: 1, 1.6, 2, 2.41, 3.02).
5. Ground truth: Anya is Java and not bundled. I wrote `docker/anya_vg.cpp`, which uses Anya's
   model: blocked cells are closed squares, the agent is a point that may slide along edges,
   and it may not squeeze diagonally between blocked cells. It runs Dijkstra on the visibility graph of
   {start, goals, convex obstacle corners}, which is exact in this model. Its line-of-sight walk uses
   exact integer arithmetic. The first version stopped the walk when either the x or the y crossing
   reached the endpoint. Paths then cut through walls and VBM looked +20% off. After fixing the walk
   to stop only when both do, a hand-checked 10x10 case gives 18.0229, as expected.
6. Added `docker/vbm_probe.cpp`. It links the unmodified `src/solver.cpp`/`environment.cpp`, sets
   an arbitrary occupancy grid, and dumps `gScore_` in full precision. Upstream text output has
   only 6 significant digits.
7. "Anya-compatible", as in the paper: every cell an exact path touches (closed squares) is marked
   free, then VBM / MSFM are rerun for that path. Marking only the cells whose interior is crossed changes
   nothing, because exact paths never enter obstacle interiors.
8. The stock `./vbm` with the shipped config reported `Starting position is invalid/occupied`,
   because (500,500) lies inside an obstacle for the fixed seed. The demo therefore uses corners
   (0,0)/(999,999), which generated obstacles never cover, and free cells picked from the lab image.
9. Upstream `interface_octave.m` problems under Octave:
   - Its `textscan(...,'Delimiter','=','CommentStyle','#')` misaligns keys and values for the
     shipped config (`structure has no member 'initialFrontline'`). A config without comments,
     blank lines or spaces in `initialFrontline` works.
   - It blocks on `waitfor(gcf)`. A no-op `waitfor.m` shim handles this.
   - Ubuntu's Octave 8.4 fails every plot headless with
     `ft_text_renderer: invalid bounding box` (with gnuplot, and with Qt under xvfb). I switched the base to
     `gnuoctave/octave:9.4.0` (also Ubuntu 24.04 with GCC 13) and added `pkg install -forge image`.
     Figures then render with gnuplot.
10. Full demo run: PASS (below).

## Result

```
[demo] 1/5 ctest ...  1/1 Test #1: visibility_cache ....   Passed
[demo] 2/5 stock ./vbm, random 1000x1000 map with 15 obstacles (fixed seed)
vstar path length: 1458.48   astar path length: 1546.36
###################### Visibility-based solver output ######################
Execution time in us: 107939us  Iterations: 760508  Nb of sources: 62
[demo] 3/5 stock ./vbm, bundled image images/lab_image_edited.png (893x646)
Execution time in us: 63405us   Nb of sources: 1897
[demo] 4/5 upstream interface_octave.m on a 300x300 random map
[octave] interface_octave.m finished, 8 figures saved
[E1] free space exactness (501x501)
  VBM             max|err|=5.684e-14  mean|err|=1.546e-16
  MSFM-1st        max|err|=1.858e+00  mean|err|=1.082e+00
  MSFM-2nd        max|err|=3.289e-01  mean|err|=1.896e-01
  MSFM-2nd+cross  max|err|=1.876e-01  mean|err|=4.729e-02
=== AcrosstheCape 768x768, start (765, 215) ===
path   Anya(exact)     VBM    VBM-AC  MSFM-1st  MSFM-2nd  MSFM-2nd+cross  MSFM-2nd+cross-AC
   1     377.652   378.343   376.549   385.456   380.536   378.917   377.112
   2     935.465   937.278   932.461   952.494   942.096   938.951   934.666
 ...
  12     535.001   535.678   533.725   544.167   538.074   536.811   535.117
 avg     700.800   701.964   698.759   714.141   705.640   703.356   700.505
  %e       0.000     0.166    -0.291     1.904     0.691     0.365    -0.042
times: VBM_ms=63.6, anya_vg_s=2.3, MSFM-1st_ms=276.1, MSFM-2nd_ms=306.4, MSFM-2nd+cross_ms=397.3
E3 (VBM vs exact, 10 paths each): maze_1 +0.607%, maze_2 +0.689%, lab_image_edited +0.089%
[E4] run time vs grid size (empty grid), host load ~11
  100x100: 0.7 ms (0.074 us/cell) ... 1000x1000: 128.2 ms (0.128 us/cell) ... 2000x2000: 663.0 ms (0.166 us/cell)
  linear fit: 0.163 us/cell, R^2=0.9907, log-log exponent=1.112  (paper: 0.298 us/cell, R^2 0.998)
checks: 10/10 OK
[demo] RESULT: PASS
```

An earlier identical run, at load average about 11.6, gave 0.136-0.142 µs/cell with R² 0.997-0.999.
Paper comparison:

| Metric | Paper | Replication |
|---|---|---|
| Free space error | exact (claimed) | max 5.7e-14 |
| VBM vs Anya, AcrosstheCape | +0.360% | +0.166% (different 12 points) |
| VBM Anya-compatible | -0.174% | -0.291% |
| MSFM (regular) | +0.925% | +1.904% (1st), +0.691% (2nd), +0.365% (2nd+cross) |
| MSFM Anya-compatible | +0.397% | -0.042% (2nd+cross) |
| VBM / MSFM time, 768² | 0.195 s / 0.268 s | 0.064 s / 0.28-0.40 s (Octave MEX) |
| Scaling | 0.298 µs/cell, R² 0.998 | 0.14-0.16 µs/cell, R² 0.991-0.999 |

## How to reproduce

```sh
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/IbrahimSquared__visibility-based-marching.git
cd IbrahimSquared__visibility-based-marching
docker build --progress=plain -t osrr/ibrahimsquared__visibility-based-marching:demo .
docker run --rm --cpus=3 --name osrr_vbm -v $PWD/results:/vbm/results \
    osrr/ibrahimsquared__visibility-based-marching:demo
# results/: experiments.json/.txt, stock vbm logs and PNGs, octave_fig*.png
# faster subset: append  bash /vbm/docker/run_demo.sh --quick
```

## Limitations / notes

- The paper's 12 AcrosstheCape start/goal points and its Anya implementation are not published.
  The replication uses 12 random points (seed 2024, at least 300 cells apart) and an independent
  exact visibility-graph solver in Anya's model instead of Anya itself. Percentages are therefore
  comparable in sign and magnitude, not identical.
- SR-WMM (the paper's other baseline) is not in the repo and was not run.
- MSFM obstacles get speed 1e-3, as in `fast_marching/new_test.m`. The paper's exact MSFM
  variant and settings are not stated. MSFM runs as an Octave MEX, so its timings are not directly
  comparable to MATLAB's.
- In 1 of 34 paths (lab_image_edited path 3) VBM is 0.014 px shorter than the exact any-angle
  value. VBM's interpolated visibility (threshold 0.5) treats grazing an obstacle corner slightly
  differently from Anya's closed-square model. The checks allow 0.05 px.
- Timings were taken on a shared host (load average about 11, container limited to 3 CPUs).
  Absolute µs/cell differ from the paper's laptop CPU. Linearity holds, with a slight upward drift
  for the largest grids (cache effects).
- The upstream `interface_octave.m` does not run on Octave with the shipped config (textscan
  parsing) and blocks on `waitfor`. Both are worked around outside the tracked files.
- The image is 4.5 GB, mostly the official Octave base image.
