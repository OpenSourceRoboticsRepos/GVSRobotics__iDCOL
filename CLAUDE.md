# CLAUDE.md

## What this is

iDCOL: implicit differentiable collision detection for strictly convex implicit shapes
(paper: "Collision Detection With Analytical Derivatives of Contact Kinematics", IEEE RA-L 2026,
doi 10.1109/LRA.2026.3732913). Contact between two shapes is posed as a scaling problem: find the
smallest common scale alpha and point x where both scaled shapes touch. The KKT conditions give a
fixed-size 6x6 nonlinear system F(z)=0, z = [x(3); s=log(alpha); lambda1; lambda2], solved by a
damped Newton method with warm starts and a surrogate/continuation fallback. The analytical
Jacobian J = dF/dz is returned and gives contact-kinematics derivatives via the implicit function
theorem. alpha > 1 means separated, alpha < 1 penetrating.

## Layout

- `core/` - the library (header + .cpp, no separate lib target)
  - `idcol_implicitfamily.hpp` - shape constructors `make_sphere/poly/tc/se/sec/custom` (ShapeSpec + radial bounds)
  - `shape_core.*` - phi, gradient, Hessian of each implicit family (shape_id 1 sphere, 2 polytope, 3 truncated cone, 4 superellipsoid, 5 superelliptic cylinder, custom via `custom_shape.hpp`)
  - `idcol_kkt.*` - F and analytical J of the KKT system
  - `idcol_newton.*` - Newton solver; `idcol_solve.*` - initial guess, surrogate (fS) retries, scaling
  - `idcol_contactpair.hpp` - `ContactPair` convenience class with automatic warm start
  - `radial_bounds.*` - inner/outer radius bounds used for initial guesses and scaling
- `examples/` - `main.cpp` (single solve), `ergodic.cpp` (paper timing benchmark: 1e6 ergodic poses per shape pair, cold/warm), `scaling_polytope.cpp` (cost vs number of faces, writes CSV), `test_support.cpp`, `test_ray.cpp`
- `mex/` + `build_mex.m` + `matlab_examples/` - MATLAB MEX bindings and demo (`main.m` solves and plots)
- `docs/` - project website incl. a WASM build

## Build / run (native)

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release   # needs Eigen3 (CMake config)
cmake --build build -j3
./build/idcol_example ; ./build/idcol_ergodic
```
Release flags include `-march=native`.

## Docker (replication)

Files added (untracked): `Dockerfile`, `.dockerignore`, `CLAUDE.md`, `docker/`.

- `docker/run_demo.sh` - default CMD: main example, support and ray tests, derivative check,
  ergodic benchmark (short by default, `ERGODIC=full` for the paper's 1e6 poses/case), Octave
  `main.m`; ends with `[demo] RESULT: PASS|FAIL`.
- `docker/check_derivatives.cpp` (+ `docker/CMakeLists.txt`) - compares analytical J with central
  finite differences of F at converged solutions for all 25 ordered shape pairs x 50 random poses,
  and checks IFT sensitivities dz/dp = -J^{-1} dF/dp against re-solving at perturbed poses.
- `docker/build_mex_octave.sh` - builds the MEX files with `mkoctfile --mex` (upstream
  `build_mex.m` uses MATLAB-only `mex.getCompilerConfigurations`).
- `docker/octave_main.m` - runs `matlab_examples/main.m` headless (gnuplot toolkit, invisible
  figure, PNG saved to `$IDCOL_PNG`).

```
docker build --progress=plain -t osrr/gvsrobotics__idcol:demo .
docker run --rm --name osrr_idcol osrr/gvsrobotics__idcol:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/gvsrobotics__idcol:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/gvsrobotics__idcol:demo osrr/gvsrobotics__idcol:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
