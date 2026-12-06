---
venue: RAL
year: 2026
repo: GVSRobotics__iDCOL
url: https://github.com/GVSRobotics/iDCOL
commit: dd7136b
paper: Collision Detection With Analytical Derivatives of Contact Kinematics
languages: C++ (Eigen), MATLAB (MEX bindings + example)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/check_derivatives.cpp, docker/CMakeLists.txt, docker/build_mex_octave.sh, docker/octave_main.m, docker/octave_shim/matrix.h, docker/octave_compat/lighting.m
base_image: ubuntu:24.04
gpu_required: "no"
data: synthetic (shapes and poses generated in code)
demo: upstream main/test_support/test_ray examples, analytical-Jacobian + IFT-sensitivity finite-difference check over 25 shape pairs, ergodic warm/cold timing benchmark (32 cases), MATLAB main.m via Octave MEX
run_command: docker build -t osrr/gvsrobotics__idcol:demo . && docker run --rm --name osrr_idcol osrr/gvsrobotics__idcol:demo
result: success
result_detail: 1250/1250 random-pose solves converged, analytical J vs FD worst rel err 5.6e-9, IFT sensitivity 240/250 within 1e-3; ergodic benchmark 32 cases x 1e6 poses 100% success, warm ~1.4-1.8 us / ~4 iters, cold median ~2.8-4.1 us; Octave main.m converged alpha=1.2495
fixes: Octave MEX build script (build_mex.m uses MATLAB-only mex.getCompilerConfigurations); matrix.h shim for Octave; lighting('phong') shim; gnuplot toolkit + pngcairo print headless; shortened ergodic copy (t_max 10) for the default run
image_size: 1.35 GB
build_minutes: 3
work_minutes: 30
date: "2026-12-06"
---

## Summary

iDCOL (C++17/Eigen) builds cleanly from upstream CMake in an Ubuntu 24.04 image. The default
container runs the upstream examples, a replication-added derivative check of the paper's central
claim (analytical contact-kinematics derivatives), a shortened copy of the paper's ergodic timing
benchmark, and the upstream MATLAB example through MEX bindings compiled with GNU Octave. It prints
`[demo] RESULT: PASS`. The full paper benchmark (`ERGODIC=full`, 1e6 poses per pair) also passed,
with 100% convergence in all 32 cases. Everything ran on the CPU; no GPU is involved.

## Repository

- `core/`: shape families (sphere, smooth polytope, truncated cone, superellipsoid, superelliptic
  cylinder, custom), KKT residual F and analytical Jacobian J for z=[x; log alpha; lambda1; lambda2],
  Newton solver with warm start and surrogate retries, and `ContactPair`.
- `examples/`: `main.cpp`, `ergodic.cpp` (paper timing benchmark), `scaling_polytope.cpp`,
  `test_support.cpp`, `test_ray.cpp`. `mex/` + `build_mex.m` + `matlab_examples/main.m` for MATLAB.
  `docs/` holds the website and a WASM build.
- No Dockerfile, no tests directory, no data needed.
- The C++ API returns J = dF/dz. `NewtonResult::T` (the pose sensitivity) is marked "to be
  implemented later", so pose derivatives have to be formed by the user via the IFT.

## Steps

1. Read README, CMakeLists and the examples. The project has a plain CMake build with 5 example
   executables and only needs Eigen3.
2. Wrote `Dockerfile` (ubuntu:24.04, build-essential, cmake, libeigen3-dev, octave, octave-dev,
   gnuplot-nox, fonts-freefont-otf). Upstream builds with `-j3`.
   - First build: `E: Unable to locate package liboctave-dev`. On noble the package is `octave-dev`.
3. Added `docker/check_derivatives.cpp`. For 5x5 ordered shape pairs x 50 random poses it compares
   the analytical J with central finite differences of `eval_F`. Every 5th pose it also compares
   the IFT sensitivity dz/dp = -J^-1 dF/dp (translation of body 2) against re-solving at p +/- h.
4. Shortened ergodic benchmark: the Docker build compiles a sed-patched copy of `ergodic.cpp`
   (`t_max 100 -> 10`, so 1e5 instead of 1e6 poses per case) for the default run. The original
   binary is used with `ERGODIC=full`.
5. Octave MEX: upstream `build_mex.m` calls MATLAB-only `mex.getCompilerConfigurations`, so
   `docker/build_mex_octave.sh` builds the same 4 MEX files with `mkoctfile --mex`.
   - `fatal error: matrix.h: No such file or directory`. Fixed with a shim `docker/octave_shim/matrix.h`
     that includes `mex.h`. All the mx* calls used are available in Octave.
6. Ran `main.m` headless (`docker/octave_main.m`: gnuplot toolkit, invisible figures):
   - `ft_text_renderer: invalid bounding box`: a font was missing. Fixed by adding fonts-freefont-otf.
   - `lighting: Invalid MODE "phong"`: Octave does not support phong. Fixed with the shim
     `docker/octave_compat/lighting.m`, which maps phong to gouraud.
   - `print -dpng` needs Ghostscript. Switched to `-dpngcairo` (gnuplot terminal).
7. The final default run gave PASS in 44 s (load avg ~15-20 from parallel replications). The full
   benchmark gave PASS in 2m23s (load avg 6-15).

## Result

Default run (`docker run --rm osrr/gvsrobotics__idcol:demo`; host load 15-20 on 16 cores):
```
[iDCOL] converged
  contact point x = -1.02889 -1.08462 -0.55223
  alpha           = 1.65699
  iterations      = 8
sphere    1000/1000  converged      0.120 us/call      (test_support; all 5 shapes 1000/1000)
poly      1000/1000  ok, max|phi|=9.839e-11, max on-ray err=4.205e-16   (test_ray; all 6 shapes ok)
pair poly  -se     converged 50/50  J-vs-FD ok 50  max rel err 8.12e-10
...
summary: solves=1250 converged=1250 jac_ok=1250 worst_jac_relerr=5.59e-09 worst_|F|=9.37e-11 sens_ok=240/250 worst_sens_relerr=2.50e-07
[derivatives] PASS
[demo] ergodic: 32 cases, 0 with success < 100%
[iDCOL] converged = 1   ||F|| = 2.302e-15   alpha = 1.249520618277296   (Octave main.m)
[octave] saved figure to /out/main.png
[demo] RESULT: PASS
```
Full paper benchmark (`-e ERGODIC=full`, 1e6 poses per case; host load avg 6-15, so timings are noisy):
```
CASE poly-poly [cold] | avg_us=4.11673 | median_us=3.871 | avg_iters=7.18246 | success=100% (1000001 succ, 0 failed)
CASE se-se [cold]     | avg_us=16.4637 | median_us=4.101 | avg_iters=10.4239 | success=100%
CASE sec-se [cold]    | avg_us=27.4071 | median_us=3.416 | avg_iters=8.39082 | success=100%
CASE poly-poly [warm] | avg_us=1.79913 | median_us=1.845 | avg_iters=3.84934 | success=100%
CASE sec-sec [warm]   | avg_us=1.44368 | median_us=1.467 | avg_iters=3.69422 | success=100%
[demo] ergodic: 32 cases, 0 with success < 100%
```
Across all 32 cases convergence was 100%. Warm-start solves took 1.4-1.8 us on average with
about 3.7-4.1 Newton iterations. Cold-start medians were 2.8-4.1 us with 7-10 iterations.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/GVSRobotics__iDCOL.git
cd GVSRobotics__iDCOL
docker build --progress=plain -t osrr/gvsrobotics__idcol:demo .
docker run --rm --name osrr_idcol osrr/gvsrobotics__idcol:demo                       # ~45 s
docker run --rm --name osrr_idcol -e ERGODIC=full -e OCTAVE=0 osrr/gvsrobotics__idcol:demo   # paper benchmark, ~2.5 min
docker run --rm -v $PWD/out:/out -e IDCOL_PNG=/out/main.png osrr/gvsrobotics__idcol:demo     # save Octave figure
docker run --rm osrr/gvsrobotics__idcol:demo /idcol/build/idcol_scaling              # polytope face-count scaling (not run here)
```
Build logs, run logs and the figure are in /data/ecervera/replication_scratch/GVSRobotics__iDCOL.

## Limitations / notes

- Upstream does not expose pose derivatives in C++ (`NewtonResult::T` is not implemented). The
  derivative claim was checked through J (exact to about 1e-9 vs FD) plus IFT sensitivities that I
  assembled myself in `check_derivatives.cpp`. In 10/250 sensitivity checks a perturbed re-solve (one of the FD reference solves at p +/- h)
  did not report convergence, so those samples were not compared. Every sample that was compared
  agreed, with a worst relative error of 2.5e-7 against the 1e-3 threshold. The PASS criterion allows 5%.
- Timings are not comparable to the paper's: the host was shared, with load averages of 6-20.
  Cold-start se-se, se-sec and sec-se have heavy p95 tails (about 100-330 us) that may be caused
  by the load. Medians are stable.
- `-march=native` in the upstream CMake ties the image to the build host's CPU.
- The Octave figure (gnuplot toolkit) is rough: no LaTeX labels (`latex: not found`), no
  transparency, and the phong lighting is mapped to gouraud. The solver output matches the MATLAB
  example path.
- The WASM web demo in `docs/` and `scaling_polytope` were not exercised.
